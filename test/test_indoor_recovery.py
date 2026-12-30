import sys
import unittest
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from indoor_recovery import bridge, RecoveryMonitor


class TestDelayedRecovery(unittest.TestCase):
    def setUp(self):
        t = np.arange(0, 24, .1)
        yaw = np.clip(t-9., 0., 3.)
        self.o = np.column_stack([t, t*.12, t*0, yaw])
        self.q = np.column_stack([t, np.where((t >= 7.) & (t < 17.), .0003, .5)])
        it = np.arange(0, 24, .005)
        self.inputs = (it, np.tile([0., 0., 9.81], (len(it), 1)),
                       np.column_stack([it*0, it*0, ((it > 9.) & (it <= 12.))*1.]))
        self.drift = self.o.copy()
        self.drift[:, 1] += np.clip((t-7.)*.1, 0., 1.)

    def test_moving_turn_preserves_translation_and_yaw(self):
        result, events = bridge(self.drift, self.q, self.inputs)
        self.assertEqual(len(events), 1)
        np.testing.assert_allclose(result, self.o, atol=1e-7)
        np.testing.assert_allclose(self.drift[-1, 1] - result[-1, 1], 1.)

    def test_no_false_repair_or_missing_anchor(self):
        for o in [self.o, self.drift[:185]]:
            path, events = bridge(o, self.q[:len(o)], self.inputs)
            np.testing.assert_array_equal(path, o)
            self.assertFalse(events)

    def test_missing_imu(self):
        gap = tuple(np.delete(x, 2000, axis=0) for x in self.inputs)
        self.assertFalse(bridge(self.drift, self.q, gap)[1])

    def test_no_early_revision(self):
        monitor = RecoveryMonitor()
        events = []
        k = 0
        it, a, g = self.inputs
        for pose, obs in zip(self.drift, self.q):
            while k < len(it) and it[k] <= pose[0]:
                monitor.sample(it[k], a[k], g[k])
                k += 1
            monitor.observation(*obs)
            event = monitor.pose(*pose)
            if event:
                events.append(event)
        self.assertEqual(len(events), 1)
        self.assertGreater(events[0]['issued'], events[0]['end'] + 3.)
        np.testing.assert_allclose(monitor.shift, [1., 0.], atol=1e-8)


if __name__ == '__main__':
    unittest.main()
