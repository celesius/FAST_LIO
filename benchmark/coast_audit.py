"""Audit localization fallback on the independent 002 prior and ros_replay clock."""
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation
from localization_suite import truth, yaw


def series(run, name):
    a = np.loadtxt(run / (name + '.csv'), skiprows=1, delimiter=',')
    t = a[:, 0]
    poses = np.tile(np.eye(4), (len(a), 1, 1))
    poses[:, :3, 3] = a[:, 3:6]
    poses[:, :3, :3] = Rotation.from_quat(a[:, 6:10]).as_matrix()
    return t, poses


def audit(run, log, prior):
    t, global_pose = series(run, 'slam')
    local_t, local_pose = series(run, 'planar')
    ids = np.searchsorted(local_t, t)
    np.testing.assert_allclose(t, local_t[ids], atol=1e-6, rtol=0)
    lidar = local_pose[ids]
    C = global_pose @ np.linalg.inv(lidar)
    ref = np.loadtxt(log / 'height.csv', delimiter=',', skiprows=1)
    M = truth(prior)
    xy = np.column_stack([np.interp(t, ref[:, 0], ref[:, k]) for k in [1, 2]])
    xy = xy @ M[:2, :2].T + M[:2, 3]
    hd = np.interp(t, ref[:, 0], np.unwrap(ref[:, 6])) + yaw(M)
    errors = np.linalg.norm(global_pose[:, :2, 3] - xy, axis=1)
    heading = np.arctan2(global_pose[:, 1, 0], global_pose[:, 0, 0])
    angle = abs(np.angle(np.exp(1j * (heading - hd)), deg=True))
    states = json.loads((run / 'status.json').read_text())
    coast = np.zeros(len(t), bool)
    for _, status in states:
        # ros_replay.py starts the sensor clock at t = 10 s.
        stamp = status['stamp_ns'] * 1.e-9 - 10.
        if status['state'] != 'STALE':
            coast[t >= stamp - 1.e-6] = status['state'] == 'COASTING'
    rows = []
    for i, j in np.flatnonzero(np.diff(np.r_[False, coast, False])).reshape(-1, 2):
        assert i > 0
        # Independent check: the local-to-global transform must be frozen.
        np.testing.assert_allclose(C[i:j] - C[i - 1], 0., atol=1.e-6)
        rel = lidar[i - 1:j, :3, 3]
        row = dict(
            start_s=round(t[i], 4), end_s=round(t[j - 1], 4),
            predicted=int(j - i), path_m=round(sum(np.linalg.norm(np.diff(rel, axis=0), axis=1)), 3),
            rmse_cm=round(np.sqrt(np.mean(errors[i:j] ** 2)) * 100, 3),
            max_cm=round(max(errors[i:j]) * 100, 3), max_yaw_deg=round(max(angle[i:j]), 3),
        )
        if j < len(t) and t[j] - t[j - 1] < .15:
            before = C[j - 1] @ lidar[j]
            residual = np.linalg.inv(before) @ global_pose[j]
            row.update(recovery_s=round(t[j], 4),
                       correction_cm=round(100 * np.linalg.norm(residual[:3, 3]), 3),
                       yaw_correction_deg=round(abs(np.degrees(yaw(residual))), 3))
        rows.append(row)
    report = dict(
        global_count=len(t), startup=int(ids[0]), predicted=int(coast.sum()),
        post_init_missing=int(len(local_t) - ids[0] - len(t)),
        max_dt=round(max(np.diff(t)), 4),
        bad=int(((errors > .30) | (angle > 5.)).sum()), segments=rows,
    )
    (run / 'coast.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report))


if __name__ == '__main__':
    audit(*map(Path, sys.argv[1:4]))
