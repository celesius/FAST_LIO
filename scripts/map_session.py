"""State transitions shared by ROS and offline session tests."""
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np

from indoor_graph import Backend, apply
from map_localizer import Localizer, MapIndex, difference
from map_store import reference, restore, save_snapshot


def write_view(view, directory, frame):
    try:
        if not save_snapshot(view, directory, frame, prepared=True):
            raise OSError('Empty map snapshot')
    finally:
        view.frames.file.close()


class LioBridge:
    """Read-only localization output policy. Never feed predictions to the matcher."""

    def __init__(self, max_s, max_m):
        if not np.isfinite([max_s, max_m]).all() or min(max_s, max_m) < 0:
            raise ValueError('Coasting limits must be finite and nonnegative')
        self.max_s, self.max_m = max_s, max_m
        self.reset()

    def reset(self):
        self.anchor = self.fixed_at = None
        self.last_t = self.last_pose = None
        self.distance = 0.0
        self.reason = None
        self.state = self.map_state = 'SEARCHING'

    @property
    def age(self):
        return None if self.fixed_at is None else self.last_t - self.fixed_at

    def discontinuity(self, t, pose):
        if not np.isfinite(t) or not np.isfinite(pose).all():
            return 'INVALID_LIO'
        if self.last_pose is None:
            return None
        dt = t - self.last_t
        if not 0 < dt <= 0.25:
            return 'LIO_GAP'
        step = np.linalg.norm(pose[:3, 3] - self.last_pose[:3, 3])
        rot = self.last_pose[:3, :3].T @ pose[:3, :3]
        # Xiaoban scan-to-scan envelope, with tolerance for small EKF corrections.
        if step > 0.03 + 1.5 * dt or np.trace(rot) < 1 + 2 * np.cos(0.05 + 3.5 * dt):
            return 'LIO_JUMP'
        if self.anchor is not None:
            self.distance += float(step)
        return None

    def update(self, loc, t, pose, cloud):
        fault = self.discontinuity(t, pose)
        if fault:
            # A reset of the continuous frame invalidates the matcher seeds as well.
            loc.initialize(None)
            self.reset()
            self.state, self.reason = 'LOST', fault
            return None
        self.last_t, self.last_pose = t, pose.copy()
        if cloud is None:
            loc.verified = False
            self.map_state = 'NO_CLOUD'
        else:
            C = loc.update(t, pose, cloud)
            self.map_state = loc.status
            if loc.verified and loc.status == 'TRACKING':
                self.anchor, self.fixed_at = C.copy(), t
                self.distance = 0.0
                self.state, self.reason = 'TRACKING', None
                return C
            if self.state == 'TRACKING' and loc.status == 'TRACKING':
                # Ordinary scans between scheduled matcher updates.
                return C
        if self.anchor is None:
            self.state = loc.status
            return None
        if not self.max_s or not self.max_m:
            self.reason = 'DISABLED'
        elif self.age > self.max_s:
            self.reason = 'TIME_LIMIT'
        elif self.distance > self.max_m:
            self.reason = 'DISTANCE_LIMIT'
        else:
            # The publisher computes C_fix @ L_now. C_fix = X_fix @ inverse(L_fix).
            self.state, self.reason = 'COASTING', None
            return self.anchor
        self.state = 'LOST'
        return None


class Session:
    def __init__(
        self,
        mode,
        source,
        output,
        frame='slam_map',
        anchor_sigma=0.0,
        tracking_period=0.45,
        submap_window=14,
        coast_max_s=20.0,
        coast_max_m=7.0,
    ):
        if mode not in ('slam', 'localization', 'incremental'):
            raise ValueError('Bad backend mode')
        if not frame or tracking_period <= 0 or not 4 <= submap_window <= 64:
            raise ValueError('Invalid frame, tracking period or submap window')
        if mode == 'localization' and not source:
            raise ValueError('Localization requires map_dir')
        if mode == 'slam' and source:
            raise ValueError('Use incremental or localization with map_dir')
        self.mode = mode
        self.bridge = LioBridge(coast_max_s, coast_max_m) if mode == 'localization' else None
        self.frame = frame
        self.directory = Path(output).expanduser().resolve()
        self.base = None
        self.localizer = self.graph = None
        self.status = 'MAPPING'
        self.dirty = False
        self.writer = self.pending_save = None
        self.conflict = False
        if source:
            root = Path(source).expanduser().resolve(strict=True)
            if mode == 'incremental' and self.directory == root:
                raise ValueError('Choose a separate output_dir for incremental mode')
            self.localizer = Localizer(
                MapIndex(*reference(root, frame)), tracking_period, submap_window
            )
            self.status = 'SEARCHING'
        if mode != 'localization':
            self.directory.mkdir(exist_ok=True, parents=True)
            if any(
                (self.directory / f).exists() for f in ('graph.json', 'optimized.pcd', 'current')
            ):
                raise ValueError('Output map already exists. Select a fresh output_dir')
            self.graph = Backend(anchor_sigma, self.directory)
            if source:
                restore(self.graph, root, frame)

    def initialize(self, pose):
        if self.localizer is None or self.base is not None:
            return False
        self.localizer.initialize(pose)
        if self.bridge:
            self.bridge.reset()
        self.status = 'SEARCHING'
        return True

    def process(self, t, pose, cloud):
        if self.bridge:
            C = self.bridge.update(self.localizer, t, pose, cloud)
            self.status = self.bridge.state
            return C, False
        fix = None
        start = False
        if self.localizer is not None:
            loc = self.localizer
            C = loc.update(t, pose, cloud)
            self.status = loc.status
            if self.base is None:
                if C is None or not loc.verified:
                    return None, False
                self.base = C.copy()
                start = True
            # All odometry factors in the new session use the SAME reference.
            # Rebuilding odometry from changing map corrections would double count.
            seed = self.base
            if self.graph.corrections and not start:
                seed = self.graph.corrections[-1] @ self.base
            if loc.verified:
                distance, angle = difference(C, seed, pose[:3, 3])
                if distance <= 0.45 and angle <= 0.14:
                    fix = C @ pose
                    self.conflict = False
                else:
                    self.conflict = True
            if self.conflict:
                self.status = 'CONFLICT'
                return None, False
            # Outside the reference coverage, the anchored session may still
            # extend into new space using LIO and its own loop constraints.
            self.status = 'EXTENDING' if loc.status != 'TRACKING' else 'MAPPING'
            pose = self.base @ pose
            cloud = apply(self.base, cloud)
        added = self.graph.add(t, pose, cloud, start=start, fix=fix)
        if start and not added:
            self.base = None
            return None, False
        if not self.graph.poses:
            return None, False
        self.dirty |= added
        C = self.graph.corrections[-1]
        return (C if self.base is None else C @ self.base), added

    def points(self):
        if self.localizer and (self.graph is None or self.base is None):
            return self.localizer.index.points
        return self.graph.map_points()

    def finish_save(self, wait=True):
        job = self.pending_save
        if job is None or (not wait and not job.done()):
            return
        self.pending_save = None
        job.result()
        self.dirty = len(self.graph.poses) != self.saving_count

    def save_loop(self):
        """Called immediately after add() has already refreshed loop corrections."""
        self.finish_save()
        if not self.graph or not self.dirty:
            return
        if self.writer is None:
            self.writer = ThreadPoolExecutor(max_workers=1, thread_name_prefix='map-save')
        view = self.graph.snapshot_view()
        self.saving_count = len(view.poses)
        self.pending_save = self.writer.submit(write_view, view, self.directory, self.frame)

    def close(self):
        try:
            self.finish_save()
        finally:
            if self.writer:
                self.writer.shutdown()
            if self.graph:
                self.graph.frames.file.close()

    def save(self):
        self.finish_save()
        if self.graph is None or (self.localizer and self.base is None):
            return False
        if self.dirty:
            if not save_snapshot(self.graph, self.directory, self.frame):
                return False
            self.dirty = False
        return bool(self.graph.poses)
