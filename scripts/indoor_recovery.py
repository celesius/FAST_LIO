"""Delayed horizontal trajectory repair for calibrated 200 Hz interval IMU.
Inputs have one shared time base. The caller retains continuous control odometry.
"""
import numpy as np
from scipy.spatial.transform import Rotation


def _integrate(t, accel, gyro):
    """Interval-end increments and force in the interval-end body frame."""
    dt = np.diff(t, prepend=t[0])
    increments = Rotation.from_rotvec(gyro * dt[:, None]).as_matrix()
    orientation = np.empty_like(increments)
    current = np.eye(3)
    for k, step in enumerate(increments):
        current = current @ step
        orientation[k] = current
    force = np.einsum('ijk,ik->ij', orientation, accel)
    up = force.mean(axis=0)
    if not 9.1 < np.linalg.norm(up) < 10.5 or up[2] < 5:
        return None
    # Use mean specific force to set tilt. Constant residual gravity and
    # initial velocity are nuisance terms in the boundary fit below.
    axis = np.cross(up / np.linalg.norm(up), [0., 0., 1.])
    norm = np.linalg.norm(axis)
    level = Rotation.from_rotvec(axis * np.arcsin(norm) / max(1e-12, norm)).as_matrix()
    orientation = level @ orientation
    yaw = np.unwrap(np.arctan2(orientation[:, 1, 0], orientation[:, 0, 0]))
    velocity = np.cumsum(force * dt[:, None], axis=0)
    # The simulated interval velocity is the mean over the preceding interval.
    position = np.cumsum(velocity * dt[:, None], axis=0)
    return position @ level[:2].T, yaw


def _estimate(odom, inputs, left, right, window):
    it, acceleration, angular_rate = inputs
    lo, hi = np.searchsorted(it, [left-window-.02, right+window+.02])
    if lo == 0 or hi >= len(it) or hi-lo < 10:
        return None
    u = it[lo:hi]
    if not np.all((np.diff(u) > .0025) & (np.diff(u) < .00751)):
        return None
    motion = _integrate(u, acceleration[lo:hi], angular_rate[lo:hi])
    if motion is None:
        return None
    x, yaw = motion
    t = odom[:, 0]
    i, j = np.searchsorted(t, [left, right])
    if j <= i or j >= len(t) or np.max(np.diff(t)) > .16:
        return None
    v = np.column_stack([np.interp(t, u, col) for col in x.T])
    angle = odom[i, 3] - np.interp(t[i], u, yaw)
    c, s = np.cos(angle), np.sin(angle)
    v = v @ np.array([[c, s], [-s, c]])
    dt = t - t[i]
    # Fit the two observed ends only. The last coefficient is the offset
    # accumulated across the gap. A nested fit guards against poor anchors.
    A = np.stack([np.ones(len(t)), dt, .5*dt**2, t >= right], axis=1)
    target = odom[:, 1:3] - v
    anchors = np.flatnonzero((t < left) | (t > right))
    if min(i, len(t)-j) < window*8:
        return None
    beta = np.linalg.lstsq(A[anchors], target[anchors], rcond=None)[0]
    fit = np.linalg.norm(A[anchors] @ beta - target[anchors], axis=1)
    shift = beta[-1]
    mag = np.linalg.norm(shift)
    residual = np.percentile(fit, 90)
    if not .50 <= mag <= 3.5 or residual > .065 or mag/(right-left) > .25:
        return None
    near = anchors[(t[anchors] > left-window*.67) & (t[anchors] < right+window*.67)]
    check = np.linalg.lstsq(A[near], target[near], rcond=None)[0][-1]
    if np.linalg.norm(shift-check) > .20:
        return None
    predicted = v[i:j] + A[i:j, :3] @ beta[:3]
    # Reject a new discontinuity at either splice.
    joined = np.vstack([odom[i-1, 1:3], predicted, odom[j, 1:3]-shift])
    if np.max(np.linalg.norm(np.diff(joined, axis=0), axis=1)) > .18:
        return None
    return predicted, shift, residual


def bridge(odom, cond, inputs, limit=.004, window=3.0):
    """Repair archived XY. odom columns t,x,y,yaw,... and cond t,ratio.
    inputs is a tuple of IMU timestamps, accelerations and angular rates.
    The last entry in each returned event is the p90 boundary residual in m.
    """
    t = odom[:, 0]
    out = np.array(odom, dtype=float, copy=True)
    for x in (t, cond[:, 0], inputs[0]):
        if not np.isfinite(x).all() or np.any(np.diff(x) <= 0):
            raise ValueError('Timestamps must be finite and strictly increasing')
    if not len(t) or not len(cond) or not len(inputs[0]):
        return out, []
    if not all(np.isfinite(x).all() for x in (odom, cond, *inputs)):
        raise ValueError('Invalid sensor data')
    weak = np.flatnonzero(cond[:, 1] < limit)
    segments = []
    if not len(weak):
        return out, segments
    for group in np.split(weak, np.flatnonzero(np.diff(cond[weak, 0]) > window) + 1):
        if len(group) < 12:
            continue
        left, right = cond[group[0], 0]-.15, cond[group[-1], 0]+.15
        if left-window < max(t[0], cond[0, 0]) or right+window > min(t[-1], cond[-1, 0]):
            continue
        if right-left > 26:
            continue
        a, i, j, b = np.searchsorted(t, [left-window, left, right, right+window])
        q = cond[(cond[:, 0] >= left-window) & (cond[:, 0] <= right+window)]
        if len(q) < 2 or np.max(np.diff(q[:, 0])) > .22:
            continue
        result = _estimate(out[a:b], inputs, left, right, window)
        if result is None:
            continue
        predicted, shift, residual = result
        out[i:j, 1:3] = predicted
        out[j:, 1:3] -= shift
        segments.append((i, j, shift.copy(), residual))
    return out, segments

class RecoveryMonitor:
    """Bounded history. Feed time-ordered input streams on a single executor.
    Emits a historical XY revision once both anchors are available. No TF or
    control feedback. Each revision refers to the continuous local frame.
    """
    def __init__(self):
        from collections import deque
        self.imu = deque(maxlen=7600)
        self.quality = deque(maxlen=380)
        self.odom = deque(maxlen=380)
        self.last_weak = None
        self.weak_count = 0
        self.shift = np.zeros(2)

    def sample(self, t, acceleration, gyro):
        self.imu.append((t, acceleration, gyro))

    def observation(self, t, ratio):
        self.quality.append((t, ratio))
        if ratio < .004:
            self.last_weak = t
            self.weak_count += 1

    def pose(self, t, x, y, yaw):
        self.odom.append((t, x, y, yaw))
        if self.last_weak is None or not self.imu or not self.quality:
            return None
        if min(t, self.imu[-1][0], self.quality[-1][0]) < self.last_weak + 3.25:
            return None
        count, last = self.weak_count, self.last_weak
        self.weak_count, self.last_weak = 0, None
        if count < 12:
            return None
        imu = tuple(np.asarray(u) for u in zip(*self.imu))
        odom = np.asarray(self.odom, dtype=float)
        path, events = bridge(odom, np.asarray(self.quality), imu)
        for i, j, offset, residual in events:
            if abs(odom[j, 0] - last) > .35:
                continue
            delta = path[i:j, 1:3] - odom[i:j, 1:3]
            delta -= path[i-1, 1:3] - odom[i-1, 1:3]
            revision = dict(issued=t, start=odom[i, 0], end=odom[j, 0],
                            stamps=odom[i:j, 0].tolist(),
                            correction=(delta - self.shift).tolist(),
                            residual=float(residual))
            self.shift += offset
            revision['following'] = (-self.shift).tolist()
            return revision
        return None
