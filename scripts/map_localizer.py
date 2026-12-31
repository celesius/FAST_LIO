"""Gravity-aligned 3-D localization. All transforms map local coordinates to map."""
from collections import deque
import math

import cv2
import numpy as np
from scipy.spatial import cKDTree

from indoor_graph import apply, inverse, voxel


def transform(angle, xyz):
    c, s = math.cos(angle), math.sin(angle)
    return np.array(
        [[c, -s, 0.0, xyz[0]], [s, c, 0.0, xyz[1]], [0.0, 0.0, 1.0, xyz[2]], [0.0, 0.0, 0.0, 1.0]]
    )


def yaw(T):
    return math.atan2(T[1, 0], T[0, 0])


def difference(a, b, center):
    return (float(np.linalg.norm(apply(a, center) - apply(b, center))), abs(yaw(a @ inverse(b))))


def sample(points, n):
    if len(points) <= n:
        return points
    return points[np.linspace(0, len(points) - 1, n, dtype=int)]


def geometry(x):
    if len(x) < 65:
        return False
    return np.linalg.eigvalsh(np.cov(x[:, :2].T))[0] > 0.040


class MapIndex:
    """Small height-band search image, with 3-D verification against mapped surfaces."""

    step = 0.16
    radius = 5.4

    def __init__(self, points, heights=(0.0,)):
        if len(points) < 100 or not np.isfinite(points).all():
            raise ValueError('Empty or invalid map')
        self.points = points
        self.tree = cKDTree(points)
        self.bands = []
        self.pad = int(np.ceil(self.radius / self.step)) + 1
        heights = np.asarray(heights)
        for key in np.unique(np.rint(heights / 0.6)):
            h = float(np.median(heights[np.rint(heights / 0.6) == key]))
            p = points[(points[:, 2] > h - 0.22) & (points[:, 2] < h + 2.35)]
            if len(p) < 100:
                continue
            lo = p[:, :2].min(0) - 0.5
            ij = np.rint((p[:, :2] - lo) / self.step).astype(int) + self.pad
            shape = ij.max(0)[::-1] + self.pad + 4
            if min(shape) < 1 or max(shape) > 2048:
                raise ValueError('Map extent exceeds global search budget')
            image = np.ones(shape, np.uint8)
            image[ij[:, 1], ij[:, 0]] = 0
            dist = cv2.distanceTransform(image, cv2.DIST_L2, 3)
            field = np.exp(-0.5 * (dist / 1.15) ** 2).astype(np.float32)
            self.bands.append((h, lo, field))
        if not self.bands:
            raise ValueError('No usable map surfaces at sensor height')

    def candidates(self, rel, center, count):
        size = 2 * self.pad + 1
        xy = sample(rel, 1300)[:, :2]
        peaks = []
        for degree in range(0, 360, 6):
            angle = math.radians(degree)
            R = transform(angle, [0.0, 0.0, 0.0])[:2, :2]
            ij = np.rint((xy @ R.T) / self.step).astype(int) + self.pad
            template = np.zeros((size, size), np.float32)
            template[ij[:, 1], ij[:, 0]] = 1.0
            template /= max(1.0, template.sum())
            for h, lo, field in self.bands:
                response = cv2.matchTemplate(field, template, cv2.TM_CCORR)
                for _ in range(3):
                    _, score, _, (x, y) = cv2.minMaxLoc(response)
                    peaks.append((score, angle, lo + [x * self.step, y * self.step], h))
                    response[max(0, y - 3) : y + 4, max(0, x - 3) : x + 4] = -1
        result = []
        for _, a, xy, z in sorted(peaks, key=lambda r: -r[0]):
            T = transform(a, [*xy, z])
            T[:3, 3] -= T[:3, :3] @ center
            if any(
                d < 0.5 and r < 0.18 for d, r in (difference(T, prev, center) for prev in result)
            ):
                continue
            result.append(T)
            if len(result) >= count:
                break
        return result

    def refine(self, points, seed, global_search):
        # Four free dimensions. Roll/pitch come from the gravity-aligned LIO.
        T = seed.copy()
        src = sample(points, 700 if global_search else 540)
        for cutoff in (
            [0.48] * 4 + [0.27] * 4 + [0.16] * 4 if global_search else [0.23] * 2 + [0.15] * 3
        ):
            x = apply(T, src)
            d, ids = self.tree.query(x, distance_upper_bound=cutoff)
            valid = d < cutoff
            if valid.sum() < max(48, len(x) * 0.24):
                return None
            a, b = x[valid], self.points[ids[valid]]
            w = 1.0 / (1.0 + (d[valid] / (0.52 * cutoff)) ** 2)
            w /= w.sum()
            u, v = w @ a, w @ b
            M = (a[:, :2] - u[:2]).T @ (w[:, None] * (b[:, :2] - v[:2]))
            step = math.atan2(M[0, 1] - M[1, 0], M.trace())
            U = transform(step, v)
            U[:3, 3] -= U[:3, :3] @ u
            T = U @ T
            if abs(step) < 0.00025 and np.linalg.norm(v - u) < 0.0007:
                break
        return T

    def score(self, points, T, check_geometry=True):
        x = sample(points, 1250)
        d = self.tree.query(apply(T, x), distance_upper_bound=0.22)[0]
        matched = d < 0.15
        if len(x) < 30 or (check_geometry and not geometry(x[matched])):
            return 0.0
        return float(np.mean(0.6 * matched + 0.4 * np.exp(-0.5 * (d / 0.085) ** 2)))

    @staticmethod
    def ranges(relative):
        # Quantize azimuth and elevation. Missing rays provide no negative evidence.
        r = np.linalg.norm(relative, axis=1)
        az = np.arctan2(relative[:, 1], relative[:, 0])
        el = np.arcsin(np.clip(relative[:, 2] / np.maximum(r, 0.01), -1.0, 1.0))
        cells = (np.floor(az * 24).astype(int) + 76) * 80 + np.floor(el * 24).astype(int) + 38
        depth = np.full(153 * 80, np.inf)
        np.minimum.at(depth, cells, r)
        return depth

    def visibility(self, points, T, center):
        # A candidate cannot put a mapped wall in front of observed surfaces.
        origin = apply(T, center)
        ids = self.tree.query_ball_point(origin, self.radius + 0.3)
        target = self.points[ids] - origin
        target = target[(target[:, 2] > -0.23) & (target[:, 2] < 2.4)]
        ref = self.ranges(target)
        view = self.ranges((points - center) @ T[:3, :3].T)
        ok = np.isfinite(view) & np.isfinite(ref)
        if ok.sum() < 60:
            return 0.5
        return float(np.mean(ref[ok] + 0.32 < view[ok]))

    def search(self, points, center, single=False):
        if not geometry(points):
            return None
        candidates = self.candidates(points - center, center, 1 if single else 13)
        fits = []
        for seed in candidates:
            T = self.refine(points, seed, True)
            if T is not None:
                fits.append((self.score(points, T), T))
        if not fits:
            return None
        fits.sort(key=lambda pair: -pair[0])
        if not single:
            fits = [
                (s - 1.1 * self.visibility(points, T, center), T)
                for s, T in fits
                if s > fits[0][0] - 0.20
            ]
            fits.sort(key=lambda pair: -pair[0])
        best, T = fits[0]
        second = 0.0
        for score, other in fits[1:]:
            d, r = difference(T, other, center)
            if d > 0.38 or r > 0.18:
                second = score
                break
        return T, best, best - second


class Localizer:
    def __init__(self, index, period=0.45, window=14):
        self.index = index
        self.period = period
        self.frames = deque(maxlen=window)
        self.status = 'SEARCHING'
        self.C = self.previous = None
        self.pending = None
        self.hint = self.vote = None
        self.consensus = False
        self.last_update = self.last_key = self.last_search = -np.inf
        self.score = self.margin = 0.0
        self.misses = self.searches = 0
        self.verified = False

    def initialize(self, map_body):
        self.verified = False
        self.C = self.previous = self.pending = None
        self.hint = map_body
        self.vote = None
        self.consensus = False
        self.frames.clear()
        self.last_key = self.last_search = self.last_update = -np.inf
        self.status = 'SEARCHING'
        self.misses = 0
        self.score = self.margin = 0.0

    def update(self, t, pose, cloud):
        self.verified = False
        if t - self.last_update < self.period:
            return self.C
        self.last_update = t
        center = pose[:3, 3]
        rel = cloud - center
        valid = (
            (rel[:, 2] > -0.22)
            & (rel[:, 2] < 2.35)
            & (np.sum(rel[:, :2] ** 2, axis=1) < self.index.radius**2)
        )
        new = sample(voxel(cloud[valid], 0.13), 1100)
        if (
            not self.frames
            or t - self.last_key >= 1.5
            or any(
                (
                    np.linalg.norm(center - self.frames[-1][0][:3, 3]) >= 0.15,
                    abs(yaw(inverse(self.frames[-1][0]) @ pose)) >= 0.10,
                )
            )
        ):
            self.frames.append((pose.copy(), new))
            self.last_key = t
        parts = [p for _, p in self.frames]
        points = voxel(np.vstack(parts + [new]), 0.14)
        points = points[np.sum((points[:, :2] - center[:2]) ** 2, axis=1) < self.index.radius**2]
        points = sample(points, 3600)
        if self.hint is not None:
            seed = self.hint @ inverse(pose)
            self.pending = transform(yaw(seed), apply(seed, center))
            self.pending[:3, 3] -= self.pending[:3, :3] @ center
            self.hint = None
        seed = self.C if self.C is not None else self.pending
        if seed is None and self.previous is not None and geometry(points):
            # A gap in map coverage does not reset the continuous odometry frame.
            # Allow recovery nearby before trying the expensive global search.
            T = self.index.refine(points, self.previous, False)
            if T is not None:
                d, a = difference(T, self.previous, center)
                if (
                    d < 0.16
                    and a < 0.06
                    and self.index.score(points, T) > 0.68
                    and self.index.score(new, T, False) > 0.55
                ):
                    self.pending = T
                    self.status = 'VERIFYING'
                    return None
        if seed is not None:
            T = self.index.refine(points, seed, False) if geometry(points) else None
            if T is not None:
                self.score = self.index.score(points, T)
                recent = self.index.score(new, T, False)
                d, a = difference(T, seed, center)
                locked = self.C is not None
                recovering = not locked and self.previous is not None
                threshold = (
                    0.60
                    if locked
                    else (0.68 if recovering else (0.88 if self.consensus else 0.925))
                )
                current_min = 0.25 if locked else (0.48 if recovering else 0.72)
                if self.score > threshold and recent > current_min and d < 0.20 and a < 0.095:
                    self.C = self.previous = T
                    self.pending = None
                    self.misses = 0
                    self.status = 'TRACKING'
                    self.verified = True
                    return self.C
            self.pending = None
            if self.C is not None:
                self.misses += 1
                self.status = 'DEGRADED'
                if self.misses < 3:
                    return self.C
                self.C = None
                self.status = 'LOST'
                return None
        self.status = 'LOST' if self.previous is not None else 'SEARCHING'
        if len(self.frames) < 4 or t - self.last_search < 1.4:
            return None
        # A narrow corner view is often indistinguishable across homes.
        # Wait for a wider view or a well-spread set of non-floor features.
        if not geometry(points):
            return None
        xy = points[:, :2] - center[:2]
        sectors = np.unique(np.floor(np.arctan2(xy[:, 1], xy[:, 0]) * 36 / np.pi))
        if len(sectors) < 52 and np.linalg.eigvalsh(np.cov(xy.T))[0] < 0.45:
            return None
        self.last_search = t
        self.searches += 1
        result = self.index.search(points, center)
        if result is not None:
            T, self.score, self.margin = result
            if self.previous is not None:
                d, a = difference(T, self.previous, center)
                if d > 0.45 or a > 0.14:
                    return None
            # A sparse map can give a low absolute score. In that case require
            # two unseeded searches with independent viewpoints and a clear lead.
            self.consensus = False
            if self.score > 0.79 and self.margin > 0.15 and len(sectors) >= 52:
                if self.vote is not None:
                    last_pose, last_T = self.vote
                    shift, turn = difference(T, last_T, center)
                    moved, turned = difference(pose, last_pose, np.zeros(3))
                    self.consensus = (
                        shift < 0.10 and turn < 0.045 and (turned > 0.65 or moved > 0.4)
                    )
                self.vote = (pose.copy(), T.copy())
            else:
                self.vote = None
            if (self.score > 0.887 and self.margin > 0.060) or self.consensus:
                self.pending = T
                self.status = 'VERIFYING'
        return None
