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
        self.status = 'SEARCHING'
        return True

    def process(self, t, pose, cloud):
        fix = None
        start = False
        if self.localizer is not None:
            loc = self.localizer
            C = loc.update(t, pose, cloud)
            self.status = loc.status
            if self.mode == 'localization':
                return (C if loc.status == 'TRACKING' else None), False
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
