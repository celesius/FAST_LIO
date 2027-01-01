import json
from pathlib import Path
import sys
import tempfile
from threading import Event
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from indoor_graph import apply, inverse
from map_localizer import transform, Localizer, MapIndex
from map_session import Session
from map_store import read_pcd, write_pcd
from test_indoor_graph import room


class Sessions(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.addCleanup(self.tmp.cleanup)
        self.target = room()
        self.source = self.root / 'original'
        self.g = self.new('slam', '', self.source)
        self.g.process(4.0, np.eye(4), self.target)
        self.assertTrue(self.g.save())

    def new(self, mode, source, dest):
        session = Session(mode, source, dest)
        if session.graph is not None:
            self.addCleanup(session.graph.frames.file.close)
        return session

    def test_extended_range_and_preview_snapshot(self):
        folder = self.root / 'wide'
        a = self.new('slam', '', folder)
        g = a.graph
        g.map_radius = 8.
        cloud = np.vstack([self.target, self.target + [6., 0., 0.], self.target + [17., 0., 0.]])
        self.assertTrue(a.process(1., np.eye(4), cloud)[1])
        v = g.snapshot_view(durable=False)
        self.addCleanup(v.frames.file.close)
        pose = transform(0., [1., 0., 0.])
        self.assertTrue(a.process(2., pose, cloud + [1., 0., 0.])[1])
        self.assertEqual(len(v.frames), 1)
        p = v.map_points()
        self.assertGreater(p[:, 0].max(), 5.15)
        self.assertLessEqual(p[:, 0].max(), 8.)
        extended = g.map_points(start=1, prefix=p)
        np.testing.assert_allclose(extended, g.map_points())
        self.assertTrue(a.save())
        restored = self.new('incremental', folder, self.root / 'resumed')
        self.assertEqual(restored.graph.map_radius, 8.)
        self.assertEqual(len(restored.graph.frames), 2)
        self.assertEqual(self.g.graph.map_radius, 5.15)

    def test_global_and_lost(self):
        # A translated origin and arbitrary yaw are unknown to the estimator.
        rng = np.random.default_rng(91)
        boxes = np.vstack(
            [
                rng.normal(0, 0.16, (300, 3)) + c
                for c in [(0.8, 0.2, 0.6), (-1.0, -0.8, 0.55), (-0.3, 0.6, 0.2)]
            ]
        )
        points = np.vstack([self.target, boxes])
        loc = Localizer(MapIndex(points))
        expected = transform(1.36, [0.74, -0.7, 0.03])
        query = apply(inverse(expected), points)
        for i in range(9):
            T = loc.update(i * 0.5, transform(i * 0.4, [0.0, 0.0, 0.0]), query)
        self.assertEqual(loc.status, 'TRACKING')
        np.testing.assert_allclose(T, expected, atol=0.045)
        for i in range(3):
            loc.update(10.0 + i, np.eye(4), np.empty((0, 3)))
        self.assertEqual(loc.status, 'LOST')
        self.assertIsNone(loc.C)

    def test_read_only_and_initial_pose(self):
        s = self.new('localization', self.source, self.root / 'unused')
        self.assertTrue(s.initialize(np.eye(4)))
        C, added = s.process(1.0, np.eye(4), self.target)
        self.assertIsNotNone(C)
        self.assertFalse(added)
        self.assertFalse(s.save())
        self.assertFalse((self.root / 'unused').exists())
        s.initialize(transform(0.0, [22.0, 0.0, 0.0]))
        self.assertIsNone(s.process(2.0, np.eye(4), self.target)[0])

    def located(self, **limits):
        s = Session('localization', self.source, self.root / 'unused', **limits)
        s.initialize(np.eye(4))
        C, added = s.process(0.0, np.eye(4), self.target)
        self.assertFalse(added)
        self.assertIsNotNone(C)
        self.assertEqual(s.status, 'TRACKING')
        return s

    def test_coast_moving_frame_and_recovery(self):
        s = Session('localization', self.source, self.root / 'unused')
        origin = transform(1.5, [3., 1., 0.])
        s.initialize(np.eye(4))
        C, _ = s.process(0., origin, apply(origin, self.target))
        for i in range(1, 32):
            step = transform(i * .04, [i * .015, -.01, .01])
            pose = origin @ step
            estimate, added = s.process(.1 * i, pose, self.target[:0])
            self.assertFalse(added)
            np.testing.assert_allclose(estimate, C)
            np.testing.assert_allclose(estimate @ pose, step, atol=.01)
            if i >= 5:
                self.assertEqual(s.status, 'COASTING')
                self.assertFalse(s.localizer.verified)
        self.assertAlmostEqual(s.bridge.age, 3.1)
        self.assertGreater(s.bridge.distance, .4)
        self.assertFalse(s.save())
        for i in range(32, 61):
            s.process(.1 * i, pose, apply(origin, self.target))
            if s.status == 'TRACKING':
                break
        self.assertEqual(s.status, 'TRACKING')
        self.assertEqual(s.bridge.age, 0.)
        self.assertEqual(s.bridge.distance, 0.)

    def test_coast_limits_do_not_reset_on_skipped_updates(self):
        s = self.located(coast_max_s=.6)
        for i in range(1, 10):
            C, _ = s.process(i / 10., np.eye(4), None)
            self.assertEqual(C is not None, i <= 6)
        self.assertEqual(s.bridge.reason, 'TIME_LIMIT')
        s = self.located(coast_max_m=.10)
        for i in range(1, 5):
            C, _ = s.process(i / 10., transform(0, [.03 * (i % 2), 0, 0]), None)
        self.assertIsNone(C)
        self.assertEqual(s.bridge.reason, 'DISTANCE_LIMIT')
        self.assertAlmostEqual(s.bridge.distance, .12)
        for params in [dict(coast_max_s=0), dict(coast_max_m=0)]:
            s = self.located(**params)
            self.assertIsNone(s.process(.1, np.eye(4), None)[0])

    def test_coast_requires_anchor_and_continuous_lio(self):
        for t, pose, fault in [
            (.4, np.eye(4), 'LIO_GAP'), (0., np.eye(4), 'LIO_GAP'),
            (.1, transform(0., [.5, 0., 0.]), 'LIO_JUMP'),
            (.1, transform(1., [0., 0., 0.]), 'LIO_JUMP'),
            (.1, np.full((4, 4), np.nan), 'INVALID_LIO'),
        ]:
            s = self.located()
            self.assertIsNone(s.process(t, pose, None)[0])
            self.assertIsNone(s.localizer.previous)
            self.assertEqual(s.bridge.reason, fault)
            self.assertIsNone(s.process(.5, np.eye(4), None)[0])
        s = self.located()
        self.assertTrue(s.initialize(None))
        self.assertIsNone(s.process(.1, np.eye(4), None)[0])
        self.assertIsNone(s.bridge.age)

    def test_bridge_is_localization_only(self):
        self.assertIsNone(self.g.bridge)
        s = self.new('incremental', self.source, self.root / 'other')
        self.assertIsNone(s.bridge)
        for v in (-1.0, np.inf, np.nan):
            with self.assertRaises(ValueError):
                self.located(coast_max_s=v)

    def test_restore_loop_measurements(self):
        for i, pos in enumerate(
            list(np.arange(0.55, 7.0, 0.55)) + list(np.arange(6.0, -0.1, -0.55))
        ):
            pose = transform(0.0, [pos, 0.0, 0.0])
            self.g.process(6.0 + 2.0 * i, pose, self.target)
        self.assertTrue(self.g.graph.loops)
        self.assertTrue(self.g.save())
        b = self.new('incremental', self.source, self.root / 'loaded').graph
        self.assertEqual(b.loops, self.g.graph.loops)
        self.assertEqual(len(b.frames), len(self.g.graph.frames))
        np.testing.assert_allclose(b.corrections, self.g.graph.corrections, atol=1.0e-4)
        self.assertLessEqual(len(b.frames.cache), 8)

    def test_restore_preserves_seeds_after_corrected_loop(self):
        # Use an explicit accepted edge to test the graph independent of ICP.
        g = self.g.graph
        rng = np.random.default_rng(187)
        world = rng.uniform(-1., 1., size=(200, 3))
        with patch.object(g, 'find_loop', return_value=None):
            for i in range(1, 42):
                pose = transform(.04 * i, [.57 * i, .14 * np.sin(i), .05])
                edge = None
                if i in (15, 31):
                    j = i - 12
                    rel = inverse(g.poses[j]) @ pose
                    constraint = transform(.02, [.08, -.13, .025]) @ rel
                    edge = dict(i=i, j=j, stamp=4. + i, measurement=constraint.tolist())
                self.assertTrue(g.add(4. + i, pose, apply(pose, world), edge=edge))
        self.g.dirty = True
        self.assertTrue(self.g.save())
        self.assertGreater(np.linalg.norm(g.corrections[-1] - np.eye(4)), .001)
        b = self.new('incremental', self.source, self.root / 'reloaded').graph
        np.testing.assert_allclose(b.corrections, g.corrections, atol=1e-10, rtol=0.)
        np.testing.assert_array_equal(b.map_points(), read_pcd(self.source / 'optimized.pcd'))

    def test_restart_no_implicit_motion_edge(self):
        base = self.source
        for k in range(2):
            dest = self.root / str(k)
            before = (base / 'graph.json').read_bytes()
            s = self.new('incremental', base, dest)
            self.assertFalse(s.save())
            self.assertIsNone(s.process(0.01, np.eye(4), self.target[:4])[0])
            self.assertEqual(len(s.graph.frames), k + 1)
            self.assertTrue(s.initialize(np.eye(4)))
            pose = transform(0.75, [12.0, 9.0, 0.0])
            C, added = s.process(0.2, pose, apply(pose, self.target))
            self.assertTrue(added)
            np.testing.assert_allclose(C @ pose, np.eye(4), atol=0.01)
            self.assertTrue(s.save())
            data = json.loads((dest / 'graph.json').read_text())
            self.assertEqual(data['sessions'], list(range(k + 2)))
            self.assertEqual(len(data['fixes']), k + 1)
            self.assertEqual(before, (base / 'graph.json').read_bytes())
            self.assertEqual(len(list(dest.glob('snapshot-*'))), 1)
            base = dest

    def test_legacy_map_retained_and_unmatched_refused(self):
        old = self.root / 'old'
        old.mkdir()
        write_pcd(old / 'optimized.pcd', self.target)
        s = self.new('incremental', old, self.root / 'next')
        for k in range(6):
            s.process(float(k), np.eye(4), self.target[:3])
        self.assertFalse(s.save())
        self.assertEqual(len(s.graph.frames), 0)
        s.initialize(np.eye(4))
        self.assertTrue(s.process(7.0, np.eye(4), self.target)[1])
        self.assertTrue(s.save())
        continued = self.new('incremental', self.root / 'next', self.root / 'new')
        self.assertEqual(len(continued.graph.frozen), len(self.target))

    def test_loss_recovery_rejects_remote_alias_until_reset(self):
        loc = Localizer(MapIndex(self.target))
        loc.initialize(np.eye(4))
        self.assertIsNotNone(loc.update(0.0, np.eye(4), self.target))
        for i in range(1, 4):
            loc.update(float(i), np.eye(4), np.empty((0, 3)))
        self.assertEqual(loc.status, 'LOST')
        wrong = transform(0.0, [6.0, 0.0, 0.0])
        with patch.object(loc.index, 'refine', return_value=None), patch.object(
            loc.index, 'search', return_value=(wrong, 0.98, 0.42)
        ) as search:
            for i in range(4, 10):
                self.assertIsNone(loc.update(float(i), np.eye(4), self.target))
            self.assertTrue(search.called)
            self.assertIsNone(loc.pending)
        loc.initialize(None)
        self.assertIsNone(loc.previous)

    def test_snapshot_isolation_and_invalid_files(self):
        old = (self.source / 'current').resolve()
        self.g.process(10.0, np.eye(4), self.target)
        with patch('map_store.write_pcd', side_effect=OSError('disk full')):
            with self.assertRaises(OSError):
                self.g.save()
        self.assertEqual(old, (self.source / 'current').resolve())
        self.assertEqual(
            len(self.new('incremental', self.source, self.root / 'still_ok').graph.frames), 1
        )
        with self.assertRaises(ValueError):
            self.new('incremental', self.source, self.source)
        (self.source / 'keyframes.bin').write_bytes(b'')
        with self.assertRaises(ValueError):
            self.new('incremental', self.source, self.root / 'broken')
        (self.source / 'optimized.pcd').write_bytes(b'')
        with self.assertRaises(ValueError):
            read_pcd(self.source / 'optimized.pcd')

    def test_background_commit_does_not_mix_later_frames(self):
        self.addCleanup(self.g.close)
        started, release = Event(), Event()

        def paused_write(path, points):
            started.set()
            if not release.wait(5):
                raise TimeoutError('test writer timed out')
            write_pcd(path, points)

        self.g.process(10.0, np.eye(4), self.target)
        with patch('map_store.write_pcd', side_effect=paused_write):
            self.g.save_loop()
            try:
                self.assertTrue(started.wait(3))
                self.g.process(16.0, np.eye(4), self.target)
                self.g.finish_save(wait=False)
                self.assertEqual(json.loads((self.source / 'graph.json').read_text())['keyframes'], 1)
            finally:
                release.set()
            self.g.finish_save()
        self.assertEqual(json.loads((self.source / 'graph.json').read_text())['keyframes'], 2)
        self.assertTrue(self.g.save())
        self.assertEqual(json.loads((self.source / 'graph.json').read_text())['keyframes'], 3)

    def test_background_failure_retry(self):
        self.addCleanup(self.g.close)
        self.g.process(10.0, np.eye(4), self.target)
        with patch('map_store.write_pcd', side_effect=OSError('disk full')):
            self.g.save_loop()
            with self.assertRaises(OSError):
                self.g.finish_save()
        self.assertTrue(self.g.dirty)
        self.assertEqual(json.loads((self.source / 'graph.json').read_text())['keyframes'], 1)
        self.assertTrue(self.g.save())
        self.assertFalse(self.g.dirty)


if __name__ == '__main__':
    unittest.main()
