"""Measure map serialization and reconstruction against registered-scan recordings."""
import sys
import json
from pathlib import Path
import struct
import time
import gc
import numpy as np
import psutil

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from map_session import Session


def rss():
    return round(psutil.Process().memory_info().rss / 1048576.0, 2)


def benchmark(log, output):
    result = dict(start_mib=rss())
    ref = json.loads((log / 'slam/graph.json').read_text())
    lookup = {round(t * 1e9): np.asarray(T) for t, T in zip(ref['stamps'], ref['local'])}
    s = Session('slam', '', output / 'saved', anchor_sigma=0.35)
    times = []
    with (log / 'scans.bin').open('rb') as f:
        while True:
            header = f.read(12)
            if len(header) != 12:
                break
            tick, n = struct.unpack('<qI', header)
            xyz = np.frombuffer(f.read(n * 12), '<f4').reshape(-1, 3)
            if tick not in lookup:
                continue
            t0 = time.perf_counter()
            s.process(tick * 1.0e-9, lookup[tick], xyz)
            times.append(1000 * (time.perf_counter() - t0))
    g = s.graph
    result.update(
        keyframes=len(g.poses),
        loops=len(g.loops),
        processed=len(times),
        before_save_mib=rss(),
        keyframe_ms=np.percentile(times, [50, 95, 99, 100]).round(3).tolist(),
    )
    tic = time.perf_counter()
    assert s.save()
    result.update(
        save_ms=(time.perf_counter() - tic) * 1000,
        saved_mib=rss(),
        files={
            f: (s.directory / f).stat().st_size
            for f in ('keyframes.bin', 'optimized.pcd', 'graph.json')
        },
        uncompressed_scan_bytes=sum(g.frames[i].nbytes for i in range(len(g.frames))),
    )
    old = np.array(g.corrections)
    g.frames.file.close()
    del s, g
    gc.collect()
    tic = time.perf_counter()
    loc = Session('localization', output / 'saved', output / 'none')
    result.update(load_index_ms=1000 * (time.perf_counter() - tic), index_mib=rss())
    del loc
    gc.collect()
    tic = time.perf_counter()
    inc = Session('incremental', output / 'saved', output / 'continued')
    result.update(
        restore_ms=1000 * (time.perf_counter() - tic),
        loaded_mib=rss(),
        max_pose_difference=float(np.max(abs(np.array(inc.graph.corrections) - old))),
    )
    print(json.dumps(result, indent=2))
    (output / 'io.json').write_text(json.dumps(result, indent=2))
    inc.graph.frames.file.close()


if __name__ == '__main__':
    benchmark(*map(Path, sys.argv[1:3]))
