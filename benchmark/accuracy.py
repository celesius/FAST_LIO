"""Compare ROS trace with simulation reference, using only the mapping session origin."""
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation
from localization_suite import truth, yaw


def measure(run, log, prior):
    heights = np.loadtxt(log / 'height.csv', delimiter=',', skiprows=1)
    M = truth(prior)
    result = {}
    for topic in ('fast', 'raw', 'planar', 'slam'):
        if not (run / (topic + '.csv')).exists():
            continue
        a = np.loadtxt(run / (topic + '.csv'), delimiter=',', skiprows=1)
        t = a[:, 0]
        xy = np.column_stack([np.interp(t, heights[:, 0], heights[:, k]) for k in (1, 2)])
        heading = np.interp(t, heights[:, 0], np.unwrap(heights[:, 6]))
        estimate = Rotation.from_quat(a[:, 6:10]).as_euler('xyz')[:, 2]
        if topic == 'slam' and prior != log:
            xy = xy @ M[:2, :2].T + M[:2, 3]
            heading += yaw(M)
        else:
            phi = estimate[0] - heading[0]
            xy = (xy - xy[0]) @ Rotation.from_euler('z', phi).as_matrix()[:2, :2].T + a[0, 3:5]
            heading += phi
        e = np.linalg.norm(xy - a[:, 3:5], axis=1)
        h = np.abs(np.angle(np.exp(1j * (estimate - heading)), deg=True))
        result[topic] = dict(
            n=len(t),
            rmse_cm=round(float(np.mean(e * e) ** 0.5 * 100), 3),
            p95_cm=round(np.percentile(e, 95) * 100, 3),
            max_cm=round(e.max() * 100, 3),
            heading_rmse_deg=round(float(np.mean(h * h) ** 0.5), 3),
            yaw_max=round(h.max(), 3),
            bad=int(((e > 0.30) | (h > 5.0)).sum()),
            longest_s=round(np.diff(t).max(), 4),
        )
    (run / 'accuracy.json').write_text(json.dumps(result, indent=2))
    print(run.name, result.get('slam', result['fast']))


if __name__ == '__main__':
    measure(*map(Path, sys.argv[1:4]))
