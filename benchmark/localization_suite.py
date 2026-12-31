"""Offline localization benchmark. The localizer never receives the pose labels."""
import os
import argparse
import csv
import json
from pathlib import Path
import sys
import time
import multiprocessing as mp
import numpy as np
import cv2

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from map_localizer import Localizer, MapIndex, transform, yaw, inverse, voxel, sample
from map_store import reference


def truth(log):
    h = np.loadtxt(log / 'height.csv', delimiter=',', skiprows=1)
    o = np.loadtxt(log / 'odometry.csv', delimiter=',', skiprows=1, max_rows=1)
    angle = np.interp(o[0], h[:, 0], np.unwrap(h[:, 6])) - o[3]
    M = transform(angle, [np.interp(o[0], h[:, 0], h[:, k]) for k in (1, 2, 3)])
    M[:3, 3] -= M[:3, :3] @ o[[1, 2, 4]]
    return inverse(M)


def errors(C, x, expected):
    e = inverse(expected) @ C @ x
    return [
        round(float(np.linalg.norm(e[:2, 3])), 5),
        round(float(abs(e[2, 3])), 5),
        round(float(abs(np.degrees(yaw(e)))), 4),
    ]


def outcome(e):
    if e is None:
        return 'reject'
    return 'ok' if e[0] <= 0.30 and e[1] <= 0.20 and e[2] <= 5.0 else 'wrong'


def task(item):
    folder, num, source, *control = item
    cv2.setNumThreads(1)
    log = (
        Path('logs') / source
        if source
        else sorted(
            p.parent.parent
            for p in Path('logs').glob(f'{num:03d}-*/slam/optimized.pcd')
            if (p.parent / 'graph.json').exists()
        )[-1]
    )
    tic = time.perf_counter()
    survey = control[0] if control else None
    idx = (
        MapIndex(np.fromfile(survey / f'{num:03d}.xyz', '<f4').reshape(-1, 3), [0.412])
        if survey
        else MapIndex(*reference(log / 'slam'))
    )
    load = time.perf_counter() - tic
    to_map = np.eye(4) if survey else truth(log)
    rows = []
    for trial in range(3):
        key = f'{num:03d}-{trial}'
        data = np.load(folder / (key + '.npz'))
        points, poses = data['points'], data['poses']
        # Baseline: one frame, best coarse peak + ICP. No temporal confirmation.
        a = points[0] - poses[0, :3]
        valid = (
            (a[:, 2] > -0.22) & (a[:, 2] < 2.35) & (np.linalg.norm(a[:, :2], axis=1) < idx.radius)
        )
        t0 = time.perf_counter()
        baseline = idx.search(
            sample(voxel(points[0, valid], 0.13), 1100), poses[0, :3], single=True
        )
        base_ms = (time.perf_counter() - t0) * 1000
        loc = Localizer(idx)
        measurements = []
        cost, tracking = [], []
        start = time.process_time()
        for i, (p, cloud) in enumerate(zip(poses, points)):
            T = transform(p[3], p[:3])
            t0 = time.perf_counter()
            C = loc.update(0.5 * i, T, cloud)
            dt = (time.perf_counter() - t0) * 1000
            if measurements:
                tracking.append(dt)
            else:
                cost.append(dt)
            if C is not None and loc.status == 'TRACKING':
                measurements.append((i, C.copy(), T, loc.score, loc.margin))
        cpu = (time.process_time() - start) * 1000
        # Ground truth is used only below.
        s = data['start']
        M = to_map @ transform(s[3], s[:3])
        expected = [M @ transform(q[3], q[:3]) for q in data['motion']]
        e0 = (
            None
            if baseline is None or baseline[1] < 0.54
            else errors(baseline[0], transform(poses[0, 3], poses[0, :3]), expected[0])
        )
        es = [errors(c, t, expected[i]) for i, c, t, _, _ in measurements]
        e = es[0] if es else None
        rows.append(
            dict(
                case=key,
                record="control" if survey else log.name,
                room=int(data['room']),
                before=outcome(e0),
                before_xy=e0[0] if e0 else '',
                before_yaw=e0[2] if e0 else '',
                after=outcome(e),
                xy=e[0] if e else '',
                z=e[1] if e else '',
                yaw_deg=e[2] if e else '',
                confirmed_s=0.5 * measurements[0][0] if e else '',
                turn_deg=measurements[0][0] * 20 if e else '',
                confirmed=len(es),
                late_errors=sum(outcome(v) == 'wrong' for v in es[1:]),
                last_status=loc.status,
                searches=loc.searches,
                score=round(measurements[0][3] if e else loc.score, 4),
                margin=round(measurements[0][4] if e else loc.margin, 4),
                load_ms=round(load * 1000, 2),
                before_ms=round(base_ms, 2),
                init_ms=round(sum(cost), 2),
                cpu_ms=round(cpu, 2),
                tracking_ms=round(np.mean(tracking), 3) if tracking else '',
            )
        )
    return rows


if __name__ == '__main__':
    args = argparse.ArgumentParser()
    args.add_argument('starts', type=Path)
    args.add_argument('results', type=Path)
    args.add_argument('--workers', type=int, default=6)
    args.add_argument('--count', type=int, default=100)
    args.add_argument(
        '--manifest', type=Path, help='Prior results CSV to pin the log chosen per scene'
    )
    args.add_argument(
        '--survey', type=Path, help='Independent known-pose survey, only for coverage control'
    )
    a = args.parse_args()
    logs = {}
    if a.manifest:
        with a.manifest.open() as f:
            logs = {int(row['case'][:3]): row['record'] for row in csv.DictReader(f)}
    with a.results.open('w') as f, mp.Pool(a.workers) as pool:
        for n, rows in enumerate(
            pool.imap(task, [(a.starts, i + 1, logs.get(i + 1), a.survey) for i in range(a.count)])
        ):
            if n == 0:
                writer = csv.DictWriter(f, fieldnames=rows[0].keys())
                writer.writeheader()
            writer.writerows(rows)
            f.flush()
            if n % 10 == 0:
                print(n + 1, flush=True)
