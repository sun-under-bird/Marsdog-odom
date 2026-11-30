import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "integration"))
from marsdog_interactive import KeyboardCommand, TrajectoryTracker


class InteractiveTest(unittest.TestCase):
    def control(self):
        return KeyboardCommand({"vx": [-.3, .4], "vy": [0., 0.], "yaw": [-.6, .6]})

    def test_keyboard_limits_stop_and_exit(self):
        control = self.control()
        for _ in range(100):
            control.enqueue(ord("W")); control.enqueue("Left")
        np.testing.assert_allclose(control.update(), [.4, 0., .6])
        for _ in range(100):
            control.enqueue(264); control.enqueue(ord("D"))
        np.testing.assert_allclose(control.update(), [-.3, 0., -.6])
        control.enqueue("space")
        np.testing.assert_array_equal(control.update(), np.zeros(3))
        control.enqueue("w"); control.enqueue(256); control.enqueue("w")
        np.testing.assert_array_equal(control.update(), np.zeros(3))
        self.assertTrue(control.finished)

    def test_warmup_does_not_queue_motion_for_later(self):
        control = self.control()
        control.enqueue("w"); control.enqueue("a")
        np.testing.assert_array_equal(control.update(enabled=False), np.zeros(3))
        np.testing.assert_array_equal(control.update(enabled=True), np.zeros(3))
        control.enqueue("w"); control.enqueue("a")
        np.testing.assert_allclose(control.update(), [.05, 0., .1])
        np.testing.assert_allclose(control.update(), [.05, 0., .1])
        control.enqueue("c")
        np.testing.assert_allclose(control.update(), [.05, 0., 0.])

    def test_initial_alignment_retains_subsequent_drift(self):
        tracker = TrajectoryTracker()
        for est_x, truth_y in [(10., 6.), (11., 7.), (12.2, 8.)]:
            tracker.add(dict(capo_x=est_x, capo_y=-4., capo_yaw=0., gt_x=5., gt_y=truth_y, gt_yaw=math.pi/2))
        np.testing.assert_allclose(tracker.truth[-1], [2., 0.], atol=1e-12)
        self.assertAlmostEqual(tracker.error, .2)
        self.assertAlmostEqual(tracker.rmse, .2/math.sqrt(3))
        self.assertAlmostEqual(tracker.path, 2.)
        # Inverse transform used by the 3D trails preserves world coordinates.
        np.testing.assert_allclose(np.array(tracker.truth) @ tracker.rotation + tracker.origin_truth,
                                   [[5., 6.], [5., 7.], [5., 8.]], atol=1e-12)

    def test_display_reduction_preserves_metrics_and_latest_point(self):
        tracker = TrajectoryTracker()
        for i in range(4000):
            tracker.add(dict(capo_x=i*.011, capo_y=0., capo_yaw=0., gt_x=i*.01, gt_y=0., gt_yaw=0.))
        self.assertLessEqual(len(tracker.truth), 3000)
        self.assertEqual(tracker.count, 4000)
        self.assertAlmostEqual(tracker.path, 39.99)
        self.assertAlmostEqual(tracker.error, 3.999)


if __name__ == "__main__":
    unittest.main()
