"""Coverage-only control. Uses known survey poses, never a replacement for measured maps."""
import argparse
from pathlib import Path
import numpy as np
import warp as wp
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation
from raycast_starts import cast


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    dev = 'cuda:0'
    wp.init()
    info = np.load('sim/rays.npz')
    directions = info['dirs'][info['valid']][::4].copy()
    rays = wp.array(directions, dtype=wp.vec3, device=dev)
    depth = wp.zeros(len(directions), dtype=float, device=dev)
    for i in range(1, 101):
        rng = np.random.default_rng(i + 725)
        source = Path('suite') / f'{i:03d}'
        data, grid = np.load(source / 'raycast.npz'), np.load(source / 'eval.npz')
        mesh = wp.Mesh(
            wp.array(data['vertices'], dtype=wp.vec3, device=dev),
            wp.array(data['indices'].ravel(), dtype=wp.int32, device=dev),
        )
        valid = grid['free'] & (distance_transform_edt(grid['grid']) >= 9)
        ys, xs = np.nonzero(valid)
        lookup = np.column_stack([grid['rooms'][ys, xs], xs // 48, ys // 48])
        # One independent viewpoint per occupied 2.4 m lattice cell and room.
        _, labels = np.unique(lookup, axis=0, return_inverse=True)
        points = []
        for j in range(int(labels.max()) + 1):
            ids = np.flatnonzero(labels == j)
            x, y = xs[ids].mean(), ys[ids].mean()
            k = ids[np.argmin((xs[ids] - x) ** 2 + (ys[ids] - y) ** 2)]
            p = np.array([(xs[k] + 0.5) * 0.05 - 22, (ys[k] + 0.5) * 0.05 - 18, 0.40])
            for a in [0.0, 120.0, 240.0]:
                R = Rotation.from_euler('z', a, degrees=True)
                wp.launch(
                    cast,
                    dim=len(directions),
                    inputs=[mesh.id, wp.vec3(*p), wp.quat(*R.as_quat()), rays, depth],
                    device=dev,
                )
                d = depth.numpy()
                take = (d > 0.16) & (d < 5.15)
                cloud = directions[take] * (d[take] + rng.normal(0, 0.01, take.sum()))[:, None]
                pts = R.apply(cloud) + p
                pts = pts[pts[:, 2] > 0.16]
                points.append(pts.astype(np.float32))
        pts = np.vstack(points)
        ijk = np.floor(pts / 0.08).astype(np.int64)
        key = ijk[:, 0] * 1000000 + ijk[:, 1] * 1000 + ijk[:, 2]
        pts[np.unique(key, return_index=True)[1]].tofile(args.output / f'{i:03d}.xyz')
        if i % 10 == 0:
            print(i, flush=True)


if __name__ == '__main__':
    main()
