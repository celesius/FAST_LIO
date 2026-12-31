"""Check an extended map against the first session frame and unseen local scans.

Assumes the partial map and the continuation replay the same sensor clock and
trajectory from ros_replay.py. Never align the two sessions separately.
"""
import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import numpy as np
from scipy.spatial.transform import Rotation

from localization_suite import Localizer, MapIndex, errors, inverse, outcome, reference, transform
from map_session import Session
from map_store import read_pcd


def evaluate(seed, run, log, queries):
    h = np.loadtxt(log / 'height.csv', delimiter=',', skiprows=1)
    a = np.loadtxt(seed / 'planar.csv', delimiter=',', skiprows=1, max_rows=1)

    def truth(t):
        v = [np.interp(t, h[:, 0], h[:, k]) for k in (1, 2, 3)]
        return transform(np.interp(t, h[:, 0], np.unwrap(h[:, 6])), v)

    angle = Rotation.from_quat(a[6:10]).as_euler('xyz')[2]
    alignment = transform(angle, a[3:6]) @ inverse(truth(a[0]))
    new = run / 'map'
    graph = json.loads((new / 'graph.json').read_text())
    original = json.loads((seed / 'map/graph.json').read_text())
    n = original['keyframes']
    assert graph['sessions'] == [0, n]
    assert graph['local'][:n] == original['local']
    assert graph['stamps'][:n] == original['stamps']
    assert graph['keyframes'] == len(graph['blocks'])
    result = dict(
        inputs=n,
        keyframes=graph['keyframes'],
        fixes=len(graph['fixes']),
        loops=len(graph['loops']),
        across=sum(e['j'] < n <= e['i'] for e in graph['loops']),
        initial_points=len(read_pcd(seed / 'map/optimized.pcd')),
        final_points=len(read_pcd(new / 'optimized.pcd')),
    )
    expected = [alignment @ truth(t - 10.0) for t in graph['stamps']]
    for field in ('local', 'optimized'):
        for name, start, stop in [('initial', 0, n), ('added', n, len(expected))]:
            diffs = np.array([
                errors(np.eye(4), np.array(graph[field][j]), expected[j])
                for j in range(start, stop)
            ])
            result[field + '_' + name] = dict(
                xy_rmse_cm=100 * np.sqrt(np.mean(diffs[:, 0] ** 2)),
                xy_max_cm=100 * max(diffs[:, 0]),
                yaw_max_deg=max(diffs[:, 2]),
            )
    with TemporaryDirectory() as out:
        tic = time.monotonic()
        s = Session('incremental', new, out)
        result['reload_ms'] = 1000 * (time.monotonic() - tic)
        assert s.status == 'SEARCHING' and not s.save()
        assert s.graph.sessions == [0, n] and len(s.graph.loops) == result['loops']
        assert len(s.graph.poses) == result['keyframes']
        assert len(s.graph.fixes) == result['fixes']
        recovered = [c @ p for c, p in zip(s.graph.corrections, s.graph.poses)]
        result['max_reload_translation_m'] = max(
            np.linalg.norm(x[:3, 3] - np.array(y)[:3, 3])
            for x, y in zip(recovered, graph['optimized'])
        )
        s.graph.frames.file.close()
    for tag, path in [('before', seed / 'map'), ('after', new)]:
        index = MapIndex(*reference(path))
        results = {}
        for file in queries:
            loc = Localizer(index)
            with np.load(file) as data:
                e = None
                for i, (p, cloud) in enumerate(zip(data['poses'], data['points'])):
                    T = transform(p[3], p[:3])
                    C = loc.update(i * 0.5, T, cloud)
                    if C is not None and loc.status == 'TRACKING':
                        start, motion = data['start'], data['motion'][i]
                        target = alignment @ transform(start[3], start[:3])
                        e = errors(C, T, target @ transform(motion[3], motion[:3]))
                        break
                results[file.parent.name + '/' + file.stem] = dict(status=outcome(e), error=e)
        result[tag] = results
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    for name in ('seed', 'run', 'log'):
        parser.add_argument(name, type=Path)
    parser.add_argument('queries', nargs='*', type=Path)
    args = parser.parse_args()
    result = evaluate(args.seed, args.run, args.log, args.queries)
    (args.run / 'resume.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))
