"""Build independent partial-FOV queries from the Isaac scene meshes (run with isaacpy)."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation
import warp as wp


@wp.kernel
def cast(
    mesh: wp.uint64,
    p: wp.vec3,
    q: wp.quat,
    directions: wp.array(dtype=wp.vec3),
    distances: wp.array(dtype=float),
):
    i = wp.tid()
    hit = wp.mesh_query_ray(mesh, p, wp.quat_rotate(q, directions[i]), 10.0)
    distances[i] = float(0.0)
    if hit.result:
        distances[i] = hit.t


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    parser.add_argument('--seed', type=int, default=271203)
    args = parser.parse_args()
    args.output.mkdir(exist_ok=True, parents=True)
    info = np.load('sim/rays.npz')
    meta = json.loads(Path('sim/odin.json').read_text())
    lever = np.array(meta['imu_position_in_lidar'])
    directions = info['dirs'][info['valid']]
    dev = 'cuda:0'
    wp.init()
    rays = wp.array(directions, dtype=wp.vec3, device=dev)
    ranges = wp.zeros(len(directions), dtype=float, device=dev)
    for number in range(1, 101):
        rng = np.random.default_rng(args.seed + number)
        scene = Path(f'suite/{number:03d}')
        grid = np.load(scene / 'eval.npz')
        space = grid['free'] & (distance_transform_edt(grid['grid']) >= 10)
        rooms = np.unique(grid['rooms'][space])
        rooms = rng.permutation(rooms[rooms != 0])
        data = np.load(scene / 'raycast.npz')
        mesh = wp.Mesh(
            wp.array(data['vertices'], dtype=wp.vec3, device=dev),
            wp.array(data['indices'].ravel(), dtype=wp.int32, device=dev),
        )
        for trial in range(3):
            room = rooms[trial % len(rooms)]
            cells = np.argwhere(space & (grid['rooms'] == room))
            xy = (cells[rng.integers(len(cells)), ::-1] + 0.5) * 0.05 - [22, 18]
            yaw0 = rng.uniform(-np.pi, np.pi)
            origin = np.r_[xy, 0.40] + Rotation.from_euler('z', yaw0).apply(lever)
            points, poses = [], []
            # Half-second sample spacing. Roll and pitch remain gravity-aligned.
            # Simulated small odometry errors do not enter the reference poses.
            for i in range(17):
                angle = i * np.deg2rad(20.0)
                pos = np.array([max(0, i - 12) * 0.045, 0.0, 0.0])
                rot = Rotation.from_euler('z', yaw0 + angle)
                offset = Rotation.from_euler('z', yaw0).apply(pos)
                p = origin + offset - rot.apply(lever)
                wp.launch(
                    cast,
                    dim=len(directions),
                    inputs=[mesh.id, wp.vec3(*p), wp.quat(*rot.as_quat()), rays, ranges],
                    device=dev,
                )
                r = ranges.numpy()
                ids = np.flatnonzero((r > 0.16) & (r <= 10.0))
                ids = rng.choice(ids, size=4400, replace=len(ids) < 4400)
                scan = directions[ids] * (r[ids] + rng.normal(0.0, 0.012, len(ids)))[:, None]
                a = angle + 0.00042 * i + rng.normal(0.0, 0.0007)
                t = (
                    pos
                    + rng.normal(0.0, 0.003, 3)
                    + np.array([0.0012 * i, -0.0004 * i, 0.0002 * i])
                )
                points.append(Rotation.from_euler('z', a).apply(scan - lever) + t)
                poses.append(np.r_[t, a, pos, angle])
            # Separate labels: only evaluator reads world start, room and exact motion.
            np.savez(
                args.output / f'{number:03d}-{trial}.npz',
                points=np.float32(points),
                poses=np.asarray(poses)[:, :4],
                motion=np.asarray(poses)[:, 4:],
                start=np.r_[origin, yaw0],
                room=room,
            )
        if number % 10 == 0:
            print(number, flush=True)


if __name__ == '__main__':
    main()
