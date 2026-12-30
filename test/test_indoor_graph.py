"""Deterministic, synthetic geometry and pose-graph regression tests."""
from pathlib import Path
import sys
import unittest
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from indoor_graph import Backend, apply, context_score, descriptor, register, verify_current, voxel


def room():
    rng = np.random.default_rng(42)
    u, v = rng.uniform(-2., 2., 3000), rng.uniform(-.4, 1.8, 3000)
    return voxel(np.vstack([np.c_[u, u*0+2., v], np.c_[u*0+2., u, v],
                             np.c_[u, u*0-2., v], np.c_[u*0-2., u, v],
                             np.c_[u/3, u*0+1., v/3]]), .105)


class GraphTests(unittest.TestCase):
    def test_single_wall_and_empty_view_rejected(self):
        x = room()
        x = x[x[:, 0] == 2.]
        self.assertIsNone(register(x, x, np.zeros(3)))
        self.assertIsNone(verify_current(np.eye(4), x, x, np.zeros(3)))
        d = descriptor(np.empty((0, 3)), np.zeros(3))
        self.assertEqual(context_score(d, d)[0], 0.)

    def test_transform_sign_and_new_scan_veto(self):
        target = room()
        offset = np.array([.044, -.03, 0.])
        fit = register(target + offset, target, np.zeros(3))
        self.assertIsNotNone(fit)
        T = verify_current(fit[0], target + offset, target, np.zeros(3))
        self.assertIsNotNone(T)
        np.testing.assert_allclose(apply(T, offset), np.zeros(3), atol=.005)
        self.assertIsNone(verify_current(T, target + 10., target, np.zeros(3)))

    def test_stationary_and_old_frames_are_not_loops(self):
        b = Backend()
        x = room()
        for t in range(100):
            b.add(t, np.eye(4), x)
        self.assertFalse(b.add(10., np.eye(4), x))
        self.assertEqual(b.trials, 0)
        self.assertEqual(b.loops, [])
        self.assertGreater(len(b.map_points()), 100)

    def test_two_views_correct_history_and_leave_input_unchanged(self):
        b = Backend()
        x = room()
        for k, pos in enumerate(list(np.arange(0., 7., .55)) + list(np.arange(6., -.1, -.55))):
            T = np.eye(4)
            offset = np.array([.05 if k >= 13 else 0., 0., 0.])
            T[0, 3] = pos + offset[0]
            b.add(k * 2., T, x + offset)
        self.assertEqual(len(b.loops), 1)
        self.assertGreaterEqual(b.trials, 2)
        self.assertLess(b.corrections[-1][0, 3], -.02)
        self.assertLess(b.corrections[10][0, 3], -.001)
        self.assertAlmostEqual(b.poses[-1][0, 3], pos+.05, places=6)
        self.assertFalse(np.allclose(b.corrections[0], b.corrections[-1]))


if __name__ == '__main__':
    unittest.main()
