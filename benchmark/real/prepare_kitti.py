"""Turn a KITTI raw *_extract.zip into a small, repeatable LiDAR + IMU replay."""
import argparse
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def velocity(scans, times, imu, R, T):
    # Estimate translation with rotational motion from the first gyro samples.
    # Neither navigation velocity nor the GPS positions are available here.
    def points(s):
        p = s[:, :3].astype(float) @ R.T + T
        return p[(p[:, 2] > -.6) & (np.linalg.norm(p, axis=1) < 42)]
    speeds = []
    for i in range(len(scans) - 1):
        dt = times[i+1] - times[i]
        w = imu[(imu[:, 0] >= times[i]) & (imu[:, 0] < times[i+1]), 4:7]
        if not len(w):
            continue
        dst, src = points(scans[i]), points(scans[i+1])
        if min(len(dst), len(src)) < 250:
            continue
        tree = cKDTree(dst)
        src = Rotation.from_rotvec(w.mean(0) * dt).apply(src[::max(1, len(src)//4500)])
        # Coarse search along the forward axis, then point-to-plane refinement.
        steps = np.arange(-.5, 3.01, .1)
        losses = [np.mean(np.minimum(tree.query(src[::5] + [d, 0, 0])[0], .35)) for d in steps]
        x = np.array([steps[np.argmin(losses)], 0., 0.])
        for _ in range(5):
            cloud = src + x
            d, idx = tree.query(cloud, k=8)
            near = d[:, -1] < .6
            if near.sum() < 100:
                break
            patch = dst[idx[near]]
            mean = patch.mean(1)
            u = patch - mean[:, None]
            _, vec = np.linalg.eigh(u.transpose(0, 2, 1) @ u)
            n = vec[:, :, 0]
            residual = np.sum(n * (mean - cloud[near]), axis=1)
            keep = abs(residual) < .18
            if keep.sum() < 80:
                break
            x += np.linalg.lstsq(n[keep], residual[keep], rcond=None)[0]
        speeds.append(x / dt)
    if not speeds:
        raise ValueError('Insufficient LiDAR overlap during rolling start')
    return np.median(speeds, axis=0)


def convert(archive, calibration, out):
    out.mkdir(parents=True, exist_ok=False)
    with ZipFile(calibration) as z:
        raw = z.read(next(i for i in z.namelist() if i.endswith('calib_imu_to_velo.txt')))
        d = {k: np.fromstring(v, sep=' ') for k, v in
             (s.split(': ', 1) for s in raw.decode().splitlines() if s.startswith(('R:', 'T:')))}
        R = d['R'].reshape(3, 3).T
        T = -R @ d['T']
    with ZipFile(archive) as z:
        def files(sensor):
            return sorted(k for k in z.namelist() if '/' + sensor + '/data/' in k and k.endswith('.txt'))
        def stamps(path):
            s = z.read(next(k for k in z.namelist() if k.endswith('/' + path + '.txt')))
            return np.array(s.decode().splitlines(), dtype='datetime64[ns]').astype(np.int64)
        imu_t = stamps('oxts/timestamps')
        begin = stamps('velodyne_points/timestamps_start')
        finish = stamps('velodyne_points/timestamps_end')
        origin = min(imu_t.min(), begin.min())
        to_time = lambda t: (t - origin) * 1.e-9 + 10.
        oxts = np.array([np.fromstring(z.read(k), sep=' ') for k in files('oxts')])
        time, ids = np.unique(imu_t, return_index=True)
        oxts = oxts[ids]
        time = to_time(time)
        imu = np.column_stack([time, oxts[:, 11:14], oxts[:, 17:20]])
        # Discard isolated startup samples before a long gap, never fill from GPS.
        gaps = np.flatnonzero(np.diff(time) > .35)
        if len(gaps) and gaps[0] < 10:
            imu = imu[gaps[0]+1:]
        begin, finish = to_time(begin), to_time(finish)
        names = files('velodyne_points')
        assert len(names) == len(begin) == len(finish)
        init, times = [], []
        for i, k in enumerate(names):
            if begin[i] < imu[0, 0] or finish[i] > imu[-1, 0]:
                continue
            p = np.fromstring(z.read(k), sep=' ', dtype=np.float32).reshape(-1, 4)
            # Rear cut, forward-facing camera trigger at the centre of the spin.
            phase = (.5 - np.arctan2(p[:, 1], p[:, 0]) / (2*np.pi))
            offsets = phase * (finish[i] - begin[i])
            frame = np.column_stack((p, offsets)).astype('<f4')
            frame = frame[np.argsort(offsets, kind='stable')]
            frame.tofile(out / f'{len(times):06}.bin')
            times.append(begin[i])
            if len(init) < 4:
                init.append(frame)
        v = velocity(init, times, imu, R, T)
        np.savez(out / 'sensors.npz', imu=imu, times=times, R=R, T=T, velocity=v)
        # This file is for offline evaluation only.
        scale = np.cos(np.deg2rad(oxts[0, 0])) * 6378137.
        x = np.deg2rad(oxts[:, 1]) * scale
        y = np.log(np.tan(np.pi / 4 + np.deg2rad(oxts[:, 0]) / 2)) * scale
        q = Rotation.from_euler('xyz', oxts[:, 3:6]).as_quat()
        np.save(out / 'reference.npy', np.column_stack([time, x-x[0], y-y[0], oxts[:, 2], q]))
        print('scans',len(times),'of',len(begin),'IMU',len(imu),'max gap',np.diff(imu[:,0]).max(),
              'initial velocity from scans',v)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    for name in ['archive', 'calibration', 'out']:
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    convert(args.archive, args.calibration, args.out)
