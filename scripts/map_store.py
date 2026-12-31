"""Bounded I/O for binary XYZ maps and compressed, restartable indoor sessions."""
import json
import os
import shutil
import tempfile
import zlib
from collections import OrderedDict
from copy import copy
from pathlib import Path

import numpy as np


def read_pcd(path):
    path = Path(path)
    fields = {}
    with path.open('rb') as f:
        for _ in range(24):
            line = f.readline(1024).decode('ascii').split()
            if not line or line[0].startswith('#'):
                continue
            fields[line[0]] = line[1:]
            if line[0] == 'DATA':
                break
        offset = f.tell()
    if (
        fields.get('DATA') != ['binary']
        or fields.get('FIELDS') != ['x', 'y', 'z']
        or fields.get('TYPE') != ['F'] * 3
        or fields.get('SIZE') != ['4'] * 3
        or fields.get('COUNT', ['1'] * 3) != ['1'] * 3
    ):
        raise ValueError('Expected binary XYZ float32 PCD')
    n = int(fields['POINTS'][0])
    if n < 1 or path.stat().st_size != offset + 12 * n:
        raise ValueError('Truncated or empty PCD')
    return np.memmap(path, dtype='<f4', mode='r', offset=offset, shape=(n, 3))


def reference(folder, frame='slam_map'):
    folder = snapshot(folder)
    graph = folder / 'graph.json'
    heights = [0.0]
    if graph.exists():
        g = json.loads(graph.read_text())
        if g['frame'] != frame:
            raise ValueError('Incompatible map frame')
        heights = np.asarray(g['optimized'])[:, 2, 3]
    return read_pcd(folder / 'optimized.pcd'), heights


def write_pcd(path, points):
    with Path(path).open('wb') as f:
        f.write(
            (
                'VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n'
                f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                f'POINTS {len(points)}\nDATA binary\n'
            ).encode('ascii')
        )
        np.asarray(points, dtype='<f4').tofile(f)
        f.flush()
        os.fsync(f.fileno())


class Frames:
    """Append-only scan blocks. The pose graph commits a prefix of this file."""

    def __init__(self, directory=None):
        self.file = (
            tempfile.TemporaryFile()
            if directory is None
            else (Path(directory) / 'keyframes.bin').open('xb+')
        )
        self.blocks = []
        self.cache = OrderedDict()

    def __del__(self):
        if hasattr(self, 'file'):
            self.file.close()

    def __len__(self):
        return len(self.blocks)

    def append(self, points, center):
        relative = np.rint((points - center) * 500.0)
        if not np.isfinite(relative).all() or np.max(np.abs(relative)) > 32767:
            raise ValueError('Keyframe exceeds quantizer')
        block = zlib.compress(relative.T.astype('<i2').tobytes(), 1)
        f = self.file
        f.seek(0, os.SEEK_END)
        self.blocks.append((f.tell(), len(block), center.copy()))
        f.write(block)

    def __getitem__(self, i):
        if isinstance(i, slice):
            return [self[j] for j in range(*i.indices(len(self)))]
        if i < 0:
            i += len(self)
        if i not in self.cache:
            offset, size, center = self.blocks[i]
            self.file.seek(offset)
            points = decode(self.file.read(size), center)
            self.cache[i] = points
            if len(self.cache) > 8:
                self.cache.popitem(last=False)
        return self.cache[i]

    def sync(self):
        self.file.flush()
        os.fsync(self.file.fileno())

    def reader(self, *, durable=True):
        """Open a committed prefix with an independent cursor for the writer thread."""
        if durable:
            self.sync()
        else:
            self.file.flush()
        handle = open(self.file.name, 'rb')
        view = copy(self)
        view.file = handle
        view.blocks = self.blocks.copy()
        view.cache = OrderedDict()
        return view


def decode(data, center):
    inflater = zlib.decompressobj()
    buf = inflater.decompress(data, 6 * 200000)
    if not inflater.eof or inflater.unused_data or not buf or len(buf) % 6:
        raise ValueError('Invalid keyframe payload')
    return (np.frombuffer(buf, '<i2').reshape(3, -1).T * 0.002 + center).astype(np.float32)


def snapshot(folder):
    folder = Path(folder)
    if (folder / 'current').is_symlink():
        return (folder / 'current').resolve(strict=True)
    return folder


def restore(graph, folder, frame):
    """Replay measured factors, never connect two sessions by a fictitious odometry edge."""
    folder = Path(folder)
    snap = snapshot(folder)
    path = snap / 'graph.json'
    data = json.loads(path.read_text()) if path.is_file() else {}
    if data.get('frame', frame) != frame:
        raise ValueError('Incorrect map frame')
    if 'format' not in data:
        # Flat legacy maps have no scans to reproject. Keep them as a frozen layer.
        graph.frozen = read_pcd(snap / 'optimized.pcd')
        graph.legacy = data
        return
    if data['format'] != 'fast-lio2-slam/1':
        raise ValueError('Unsupported graph format')
    if data.get('frozen'):
        graph.frozen = read_pcd(folder / 'frozen.pcd')
        graph.legacy = json.loads((folder / 'frozen.json').read_text())
    graph.anchor_sigma = float(data['anchor_sigma'])
    graph.map_radius = float(data.get('map_radius', 5.15))
    if not 5.15 <= graph.map_radius <= 50.:
        raise ValueError('Invalid saved map radius')
    n = data['keyframes']
    if not all(len(data[k]) == n for k in ('local', 'optimized', 'stamps', 'blocks')):
        raise ValueError('Inconsistent graph length')
    loops = {e['i']: e for e in data['loops']}
    fixes = {int(k): np.asarray(v) for k, v in data['fixes'].items()}
    starts = set(data['sessions'])
    with (folder / 'keyframes.bin').open('rb') as f:
        for i, (stamp, local, size) in enumerate(
            zip(data['stamps'], data['local'], data['blocks'])
        ):
            pose = np.asarray(local)
            if not 0 < size < 2**22 or pose.shape != (4, 4) or not np.isfinite(pose).all():
                raise ValueError('Invalid scan record')
            try:
                cloud = decode(f.read(size), pose[:3, 3])
            except zlib.error as exc:
                raise ValueError('Damaged keyframe block') from exc
            if not graph.add(
                stamp,
                pose,
                cloud,
                start=i in starts,
                fix=fixes.get(i),
                replay=True,
                edge=loops.get(i),
            ):
                raise ValueError('Rejected archived frame')
    graph.trials = data['trials']
    graph.refresh()


def save_snapshot(graph, directory, frame, *, prepared=False):
    """Publish PCD and graph as one generation. Never overwrite the source map."""
    if not graph.poses:
        return False
    directory = Path(directory)
    if not prepared:
        graph.refresh()
        graph.frames.sync()
    if graph.frozen is not None and not (directory / 'frozen.json').exists():
        write_pcd(directory / 'frozen.pcd', graph.frozen)
        (directory / 'frozen.json').write_text(json.dumps(graph.legacy))
    result = dict(
        format='fast-lio2-slam/1',
        frame=frame,
        anchor_sigma=graph.anchor_sigma,
        map_radius=graph.map_radius,
        keyframes=len(graph.frames),
        trials=graph.trials,
        stamps=graph.stamps,
        loops=graph.loops,
        blocks=[b[1] for b in graph.frames.blocks],
        sessions=graph.sessions,
        fixes=graph.fixes,
        frozen=graph.frozen is not None,
        local=[p.tolist() for p in graph.poses],
        optimized=[(c @ p).tolist() for c, p in zip(graph.corrections, graph.poses)],
    )
    old = snapshot(directory)
    dest = Path(tempfile.mkdtemp(prefix='snapshot-', dir=directory))
    try:
        write_pcd(dest / 'optimized.pcd', graph.map_points())
        with (dest / 'graph.json').open('w') as f:
            json.dump(result, f, separators=(',', ':'), allow_nan=False)
            f.flush()
            os.fsync(f.fileno())
        for name in ('graph.json', 'optimized.pcd'):
            link = directory / name
            if not link.is_symlink():
                link.symlink_to(Path('current') / name)
        tmp = directory / '.next'
        tmp.unlink(missing_ok=True)
        tmp.symlink_to(dest.name)
        os.replace(tmp, directory / 'current')
    except Exception:
        shutil.rmtree(dest, ignore_errors=True)
        raise
    if old.parent == directory.resolve() and old.name.startswith('snapshot-'):
        shutil.rmtree(old, ignore_errors=True)
    return True
