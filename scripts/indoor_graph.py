"""Short-range Scan Context, independent 3D geometry checks and SE(3) iSAM2."""
import math
from copy import copy
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import gtsam as g
from map_store import Frames


def apply(T, p):
    return p @ T[:3, :3].T + T[:3, 3]


def inverse(T):
    out = np.eye(4)
    out[:3, :3] = T[:3, :3].T
    out[:3, 3] = -out[:3, :3] @ T[:3, 3]
    return out


def voxel(p, step):
    if not len(p):
        return p
    cells = np.floor(p / step).astype(np.int32)
    lo = cells.min(0)
    dims = cells.max(0).astype(np.int64) - lo + 1
    keys = (cells.astype(np.int64) - lo) @ [1, dims[0], dims[0] * dims[1]]
    return p[np.unique(keys, return_index=True)[1]]


def descriptor(points, origin, radius=5., rings=15, sectors=48):
    # Gravity-aligned submaps have a common yaw reference. Retain empty sectors.
    x, y, z = (points - origin).T
    r = np.hypot(x, y)
    mask = (r < radius) & (r > .18) & (z > -.23) & (z < 2.8)
    rows = np.floor(r[mask] * rings / radius).astype(int)
    cols = np.floor(np.arctan2(y[mask], x[mask]) * sectors / (2 * np.pi)).astype(int)
    d = np.zeros((rings, sectors), np.float32)
    np.maximum.at(d, (rows, cols % sectors), z[mask] + .35)
    return d / np.maximum(1.e-6, np.linalg.norm(d, axis=0))


def context_score(a, b):
    # Do not treat a pair of tiny overlapping sectors as a confident match.
    best = (0., 0)
    for shift in (0, -1, 1, -2, 2):
        rolled = np.roll(a, shift, axis=1)
        shared = a.shape[1] - np.count_nonzero(
            (rolled.max(0) == 0) | (b.max(0) == 0))
        if shared >= 10:
            score = float((rolled * b).sum()) / shared * min(1., shared / 18.)
            if score > best[0]:
                best = (score, shift)
    return best


def register(src, dst, center, shift=0):
    """Source-to-target point ICP, verified in both directions on non-floor hits."""
    if min(len(src), len(dst)) < 150:
        return None
    tree = cKDTree(dst)
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler('z', shift * np.pi / 24).as_matrix()
    T[:3, 3] = center - T[:3, :3] @ center
    for cutoff, count in ((.50, 14), (.20, 12), (.11, 8)):
        for _ in range(count):
            p = apply(T, src)
            d, j = tree.query(p, distance_upper_bound=cutoff)
            ok = d < cutoff
            if ok.sum() < max(120, .22 * len(p)):
                return None
            x, y = p[ok], dst[j[ok]]
            w = (1 / (1 + (d[ok] / (.45 * cutoff))**2))[:, None]
            w /= w.sum()
            u, v = (x * w).sum(0), (y * w).sum(0)
            U, _, V = np.linalg.svd(((x - u) * w).T @ (y - v))
            R = V.T @ np.diag([1., 1., np.linalg.det(V.T @ U.T)]) @ U.T
            T[:3, :] = R @ T[:3, :]
            T[:3, 3] += v - R @ u
            if np.linalg.norm(u - v) < .0003 and np.linalg.norm(R - np.eye(3)) < .0004:
                break
    p = apply(T, src)
    a, b = p[p[:, 2] > center[2] - .20], dst[dst[:, 2] > center[2] - .20]
    if min(len(a), len(b)) < 120:
        return None
    d, j = cKDTree(b).query(a)
    good = d < .115
    overlap = min(float(good.mean()), float((cKDTree(a).query(b)[0] < .115).mean()))
    if overlap < .41 or good.sum() < 100:
        return None
    error = float(np.sqrt(np.mean(d[good]**2)))
    delta = apply(T, center) - center
    rv = Rotation.from_matrix(T[:3, :3]).as_rotvec()
    if (error > .075 or np.linalg.norm(delta) > .65 or abs(delta[2]) > .22
            or np.linalg.norm(rv[:2]) > .07 or abs(rv[2]) > .18):
        return None
    # A single plane or a corridor without end walls cannot fix all translations.
    hits = b[j[good]][::3]
    local = b[cKDTree(b).query(hits, k=10)[1]]
    local -= local.mean(1, keepdims=True)
    vals, vecs = np.linalg.eigh(local.transpose(0, 2, 1) @ local)
    normals = vecs[(vals[:, 1] > 3 * vals[:, 0]) & (vals[:, 1] > .003), :2, 0]
    if len(normals) < 40 or np.linalg.eigvalsh(normals.T @ normals / len(normals))[0] < .055:
        return None
    return T, overlap, error


def verify_current(T, hits, target, center):
    """Check the newest scan against history, without pooling earlier source scans."""
    hits = voxel(hits[hits[:,2] > center[2] - .20], .095)
    target = target[target[:,2] > center[2] - .20]
    if min(len(hits), len(target)) < 100:
        return None
    tree = cKDTree(target)
    nn = target[tree.query(target, k=10)[1]]
    nn -= nn.mean(1, keepdims=True)
    vals, vecs = np.linalg.eigh(nn.transpose(0,2,1) @ nn)
    planar = (vals[:,1] > 5*vals[:,0]) & (vals[:,1] > .006)
    U = T.copy()
    for _ in range(6):
        src = apply(U, hits)
        d, j = tree.query(src)
        good = (d < .19) & planar[j]
        if good.sum() < max(60, len(src)*.28):
            return None
        n = vecs[j[good],:,0]
        x = src[good]
        r = ((x - target[j[good]]) * n).sum(1)
        A = np.column_stack([n[:,:2], np.cross(x-center,n)[:,2]])
        w = 1/(1+(r/.035)**2)
        H = A.T @ (w[:,None] * A)
        if np.linalg.eigvalsh(H)[0] < .017 * len(x):
            return None
        step = np.linalg.solve(H+np.diag([2.,2.,8.]), -A.T @ (w*r))
        R = Rotation.from_euler('z',step[2]).as_matrix()
        U[:3,:3] = R @ U[:3,:3]
        U[:3,3] = R @ (U[:3,3]-center) + center + np.r_[step[:2],0.]
        if np.linalg.norm(step) < .0005:
            break
    if (np.linalg.norm(apply(U,center)-apply(T,center)) > .09 or
            np.mean(abs(r)<.045) < .65 or np.median(abs(r)) > .032):
        return None
    return U


class Backend:
    def __init__(self, anchor_sigma=0., directory=None):
        if not np.isfinite(anchor_sigma) or anchor_sigma < 0:
            raise ValueError('anchor_sigma must be finite and nonnegative')
        self.anchor_sigma = anchor_sigma
        self.map_radius = 5.15
        self.poses, self.frames, self.stamps, self.paths = [], Frames(directory), [], []
        self.descriptors, self.sessions, self.fixes = [], [], {}
        self.frozen = self.legacy = None
        self.solver = g.ISAM2()
        self.corrections, self.loops = [], []
        self.last_loop = -1e6
        self.length = 0.
        self.trials = 0
        self.pending = None
        self.last_loop_path = -100.
        self.confirmations = 0
        self.prev = None

    def submap(self, i):
        # Materialize a submap only for an active candidate, never across a restart.
        start = max(s for s in self.sessions if s <= i)
        sub = voxel(np.vstack(self.frames[max(i-4, start):i+1]), .135)
        return sub[np.linalg.norm(sub-self.poses[i][:3, 3], axis=1) < 5.]

    def add(self, stamp, pose, cloud, *, start=False, fix=None, replay=False, edge=None):
        if (not np.isfinite(pose).all() or not np.isfinite(stamp)
                or (self.stamps and not start and stamp <= self.stamps[-1])):
            return False
        xyz = pose[:3, 3]
        if self.prev is not None and not start:
            self.length += np.linalg.norm(xyz - self.prev)
        self.prev = xyz.copy()
        i = len(self.poses)
        if i and not start:
            rel = inverse(self.poses[-1]) @ pose
            if not replay and (np.linalg.norm(rel[:3, 3]) < .48 and
                    Rotation.from_matrix(rel[:3, :3]).magnitude() < .48 and
                    stamp - self.stamps[-1] < 5.):
                return False
        if not replay:
            cloud = cloud[np.isfinite(cloud).all(1)]
            ranges = np.linalg.norm(cloud - xyz, axis=1)
            near = cloud[ranges < 5.15]
            far = cloud[(ranges >= 5.15) & (ranges < self.map_radius)]
            cloud = near
            if len(far):
                cloud = np.vstack([near, voxel(far, .30)])
            if len(cloud) < 80:
                return False
            cloud = voxel(cloud, .075)
        if not i or start:
            if i and fix is None:
                raise ValueError('Restart requires a verified map match')
            self.sessions.append(i)
            self.last_loop, self.last_loop_path = -1e6, -100.
            self.pending = None
        self.frames.append(cloud, xyz)
        self.poses.append(pose.copy())
        self.paths.append(self.length)
        self.stamps.append(stamp)
        self.corrections.append(self.corrections[-1].copy() if i and not start else np.eye(4))
        sub = self.submap(i)
        self.descriptors.append(descriptor(sub, xyz))
        graph, initial = g.NonlinearFactorGraph(), g.Values()
        seed = self.corrections[i] @ pose
        initial.insert(i, g.Pose3(seed))
        diag = g.noiseModel.Diagonal.Sigmas
        if i == 0:
            graph.add(g.PriorFactorPose3(0, g.Pose3(pose), diag(np.full(6, 1e-5))))
        elif not start:
            noise = diag(np.array([.0006, .0006, .0012, .032, .032, .008]))
            graph.add(g.BetweenFactorPose3(i-1, i, g.Pose3(rel), noise))
            # A scan-to-map frontend already includes long-baseline links.
            # A weak regularizer limits deformation of well-aligned segments.
            # It is a tuning term, not an independent position measurement.
            if self.anchor_sigma and i % 5 == 0:
                sigma = self.anchor_sigma
                anchor = diag(np.array([.03, .03, .03, sigma, sigma, sigma]))
                graph.add(g.PriorFactorPose3(i, g.Pose3(pose), anchor))
        if fix is not None:
            self.fixes[i] = fix.tolist()
            noise = diag(np.array([.04, .04, .04, .09, .09, .08]))
            robust = g.noiseModel.Robust.Create(g.noiseModel.mEstimator.Huber.Create(1.345), noise)
            graph.add(g.PriorFactorPose3(i, g.Pose3(fix), robust))
        found = self.find_loop(i) if not replay and i >= 12 and stamp - self.last_loop > 9. and self.length - self.last_loop_path > 3. else None
        if found is not None:
            j, T, score, overlap, error = found
            measurement = inverse(self.corrections[j] @ self.poses[j]) @ T @ seed
            edge = dict(i=i, j=j, stamp=stamp, score=score, overlap=overlap,
                        rmse=error, measurement=measurement.tolist(),
                        change=float(np.linalg.norm(apply(T, seed[:3,3])-seed[:3,3])))
        if edge is not None:
            noise = diag(np.array([.025, .025, .032, .065, .065, .055]))
            robust = g.noiseModel.Robust.Create(g.noiseModel.mEstimator.Huber.Create(1.345), noise)
            graph.add(g.BetweenFactorPose3(edge['j'], i, g.Pose3(np.array(edge['measurement'])), robust))
            self.last_loop, self.last_loop_path = stamp, self.length
            self.loops.append(edge)
        self.solver.update(graph, initial)
        if edge is not None:
            for _ in range(4):
                self.solver.update()
        if edge is not None or fix is not None or (self.loops and self.anchor_sigma and i % 5 == 0):
            if replay:
                # The next iSAM2 initial value uses the previous correction.
                # Restore the same seed as live mapping, without refreshing
                # every past pose. restore() refreshes the full graph once.
                self.corrections[i] = self.solver.calculateEstimatePose3(i).matrix() @ inverse(pose)
            else:
                self.refresh()
        return True

    def refresh(self):
        result = self.solver.calculateEstimate()
        self.corrections = [result.atPose3(k).matrix() @ inverse(p)
                            for k, p in enumerate(self.poses)]

    def snapshot_view(self, *, durable=True):
        """Freeze append-only metadata after a loop. Never use iSAM2 off-thread."""
        view = copy(self)
        view.solver = view.descriptors = view.paths = None
        for field in ('poses', 'stamps', 'sessions', 'fixes', 'loops', 'corrections'):
            # Existing entries are immutable. refresh() replaces the full list.
            setattr(view, field, getattr(self, field).copy())
        view.frames = self.frames.reader(durable=durable)
        return view

    def find_loop(self, i):
        pose = self.corrections[i] @ self.poses[i]
        candidates = []
        for j in range(i-10):
            if j >= self.sessions[-1] and (self.stamps[i]-self.stamps[j] < 30 or
                                          self.paths[i]-self.paths[j] < 10):
                continue
            d = np.linalg.norm((self.corrections[j] @ self.poses[j])[:3,3] - pose[:3,3])
            if d > 1.6:
                continue
            score, shift = context_score(self.descriptors[i], self.descriptors[j])
            if score > .30:
                candidates.append((score - .14*d, score, j, shift))
        if not candidates:
            return None
        src = apply(self.corrections[i], self.submap(i))
        for _, score, j, shift in sorted(candidates, reverse=True)[:2]:
            self.trials += 1
            dst = apply(self.corrections[j], self.submap(j))
            fit = register(src, dst, pose[:3,3], shift)
            if fit is None:
                continue
            T, overlap, error = fit
            if overlap < .52 or error > .071:
                continue
            T = verify_current(T, apply(self.corrections[i], self.frames[i]), dst, pose[:3,3])
            if T is None:
                continue
            # Independent current keyframes must vote for the same global correction.
            old = self.pending
            self.pending = i, j, T
            if old is None:
                return None
            k, l, prior = old
            if (self.stamps[i]-self.stamps[k] > 5. or
                    self.paths[i]-self.paths[k] < .32 or
                    np.linalg.norm(self.poses[j][:3,3]-self.poses[l][:3,3]) > 2.5):
                return None
            if (np.linalg.norm(apply(prior, pose[:3,3])-apply(T, pose[:3,3])) > .085 or
                    Rotation.from_matrix(prior[:3,:3].T @ T[:3,:3]).magnitude() > .028):
                return None
            self.confirmations += 1
            self.pending = None
            return j, T, score, overlap, error
        return None

    def map_points(self, resolution=.08, *, start=0, prefix=None):
        if self.map_radius > 5.15:
            resolution = max(resolution, .20)
        result = self.frozen if self.frozen is not None else np.empty((0,3), np.float32)
        if prefix is not None:
            result = prefix
        # Peak allocation is a voxel map plus one chunk, not every historical return.
        for lo in range(start, len(self.frames), 32):
            batch = [apply(self.corrections[k], self.frames[k]).astype(np.float32)
                     for k in range(lo, min(lo+32, len(self.frames)))]
            result = voxel(np.vstack([result] + batch), resolution)
        return result
