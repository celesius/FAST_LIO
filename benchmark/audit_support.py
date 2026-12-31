"""Offline-only coverage diagnostic and a deliberately wrong-map negative control."""
import csv
from pathlib import Path
import sys
import multiprocessing as mp

import cv2
import numpy as np

from localization_suite import truth, Localizer, MapIndex, transform, reference, voxel
from indoor_graph import apply


def check(item):
    folder, number, before, other = item
    cv2.setNumThreads(1)
    log = Path('logs') / before[0]['record']
    index = MapIndex(*reference(log / 'slam'))
    to_map = truth(log)
    negative = Localizer(MapIndex(*reference(Path('logs') / other / 'slam')))
    result = []
    for r in before:
        data = np.load(folder / (r['case'] + '.npz'))
        s = data['start']
        M = to_map @ transform(s[3], s[:3])
        # Only used for analysis AFTER the actual benchmark. Include walls above ground.
        scan = voxel(np.vstack(data['points']), 0.14)
        scan = scan[
            (scan[:, 2] > -0.22) & (scan[:, 2] < 2.35) & (np.linalg.norm(scan[:, :2], axis=1) < 5.4)
        ]
        d = index.tree.query(apply(M, scan), distance_upper_bound=0.30)[0]
        r['support_30cm'] = round(float(np.mean(d < 0.30)), 4)
        r['wrong_map'] = ''
        if r['case'].endswith('-0'):
            r['wrong_map'] = 'reject'
            for i, (p, cloud) in enumerate(zip(data['poses'], data['points'])):
                if negative.update(0.5 * i, transform(p[3], p[:3]), cloud) is not None:
                    r['wrong_map'] = 'accepted'
                    break
        result.append(r)
    return result


if __name__ == '__main__':
    rows = list(csv.DictReader(open(sys.argv[2])))
    with mp.Pool(5) as pool, open(sys.argv[3], 'w') as f:
        jobs = [
            (Path(sys.argv[1]), i + 1, rows[3 * i : 3 * i + 3], rows[3 * ((i + 1) % 100)]["record"])
            for i in range(100)
        ]
        for i, batch in enumerate(pool.imap(check, jobs)):
            if i == 0:
                writer = csv.DictWriter(f, fieldnames=batch[0].keys())
                writer.writeheader()
            writer.writerows(batch)
