"""Evaluate recorded results after stopping the estimator. No scale fitting or time shifting."""
from argparse import ArgumentParser
import json
import re
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation, Slerp


def align(a, b):
    """SE(3) least squares, row vectors, rotations only (no reflection)."""
    x, y = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a-x).T @ (b-y))
    r = u @ np.diag([1., 1., np.linalg.det(u @ vt)]) @ vt
    return (a-x) @ r + y


def compare(t, x, ref):
    clock, ids = np.unique(ref[:, 0], return_index=True)
    k = np.clip(np.searchsorted(clock, t), 1, len(clock)-1)
    mask = (t >= clock[0]) & (t <= clock[-1]) & (clock[k] - clock[k-1] < .2)
    if mask.sum() < 10:
        raise ValueError('Insufficient timestamp overlap')
    b = np.array([np.interp(t[mask], clock, r) for r in ref[ids, 1:4].T]).T
    a = align(x[mask], b)
    e = np.linalg.norm(a-b, axis=1)
    return dict(pairs=len(e), rmse_m=np.sqrt(np.mean(e**2)), p95_m=np.percentile(e, 95),
                max_m=e.max(), last_m=e[-1])


def evaluate(data, run, hilti_ref=None):
    inputs = np.load(data/'sensors.npz')
    ref = lever = None
    if hilti_ref:
        ref = np.loadtxt(hilti_ref)
        ref[:, 0] -= float(inputs['origin'])
    elif (data/'prism.npy').is_file():
        ref = np.load(data/'prism.npy')
        lever = np.load(data/'lever.npy')
    elif (data/'reference.npy').is_file():
        ref = np.load(data/'reference.npy')
    graph = json.loads((run/'map/graph.json').read_text())
    results = dict(scans=len(inputs['times']), keyframes=graph['keyframes'],
                   loop_trials=graph['trials'], loops=len(graph['loops']),
                   pcd_bytes=(run/'map/optimized.pcd').stat().st_size)
    results['input_max_imu_gap_ms'] = float(np.diff(inputs['imu'][:,0]).max() * 1000.)
    mapping = yaml.safe_load((run/'input.yaml').read_text())['/**']['ros__parameters']['mapping']
    if 0 < mapping.get('imu_gap_warning_s', 0) <= .025:
        observed = [float(v) for v in re.findall(
            r'IMU gap ([0-9.eE+-]+) s at', (run/'launch.log').read_text()) if float(v) > .025]
        results['imu_warnings_over_25ms'] = len(observed)
        results['largest_warning_ms'] = max(observed) * 1000 if observed else None
    for name in ['lio', 'slam', 'optimized']:
        if name == 'optimized':
            a = np.array(graph['optimized'])
            t, p, q = np.array(graph['stamps']), a[:, :3, 3], Rotation.from_matrix(a[:, :3,:3])
        else:
            a = np.loadtxt(run/(name+'.csv'), delimiter=',', skiprows=1)
            t, p, q = a[:,0], a[:,1:4], Rotation.from_quat(a[:,4:])
        gaps = np.diff(t)
        if np.any(gaps <= 0) or not np.isfinite(p).all():
            raise ValueError('Invalid trajectory')
        step = np.linalg.norm(np.diff(p, axis=0), axis=1)
        scores = dict(count=len(t), duration_s=t[-1]-t[0], length_m=step.sum(),
                      z_range_m=np.ptp(p[:,2]), largest_step_m=step.max(),
                      max_gap_s=gaps.max(), gaps_over_150ms=int(np.sum(gaps > .15)))
        if ref is not None:
            x = p if lever is None else p + q.apply(lever)
            scores['aligned'] = compare(t, x, ref)
        if name == 'lio':
            u = inputs['imu']
            u = u[(u[:,0]>=t[0]) & (u[:,0]<=t[-1])]
            world = Slerp(t, q)(u[:,0]).apply(u[:,1:4])
            means = [world[(u[:,0]>=b)&(u[:,0]<b+10)].mean(0)
                     for b in np.arange(np.floor(t[0]), t[-1]-8, 10)]
            if means:
                tilt = np.array([np.degrees(np.arctan2(np.linalg.norm(v[:2]), v[2])) for v in means])
                scores.update(peak_vertical_deg=tilt.max(), median_vertical_deg=np.median(tilt))
        results[name] = scores
    return results


if __name__ == '__main__':
    p = ArgumentParser()
    p.add_argument('data', type=Path)
    p.add_argument('run', type=Path)
    p.add_argument('--hilti-ref', type=Path)
    args = p.parse_args()
    output = json.dumps(evaluate(args.data, args.run, args.hilti_ref), indent=2, allow_nan=False)
    (args.run/'metrics.json').write_text(output+'\n')
    print(output)
