"""Model, controller and end-to-end checks. Run with python -m unittest -v."""
from dataclasses import replace
from math import atan, degrees, hypot, pi, radians, tan
import unittest

from run_day2 import CONTROLLERS, OFFSETS, Setup, simulate, summarize
from tracking import Bicycle, Pose, pure_pursuit, stanley


class MotionTests(unittest.TestCase):
    def test_stationary_and_aligned(self):
        car = Bicycle()
        pose = Pose(2, -1, pi / 2)
        stopped, _ = car.step(pose, 0, radians(20))
        self.assertEqual(stopped, pose)
        forward, _ = car.step(pose, 3, 0)
        self.assertAlmostEqual(forward.x, 2)
        self.assertAlmostEqual(forward.y, -.7)
        self.assertAlmostEqual(forward.yaw, pi / 2)
        self.assertAlmostEqual(car.front_axle(pose)[1], 1.9)

    def test_symmetric_lock_and_turning_radius(self):
        car = Bicycle()
        for sign in (-1, 1):
            pose, actual = car.step(Pose(0, 0), 3, sign * radians(65))
            self.assertAlmostEqual(degrees(actual), sign * 30)
            self.assertAlmostEqual(pose.x, .3)
            self.assertEqual(pose.y, 0)
            self.assertAlmostEqual(.3 / pose.yaw, sign * 2.9 / tan(pi / 6))

    def test_controller_geometry_in_a_rotated_frame(self):
        # Road points north along x=0, car one metre to the left (west).
        car, pose = Bicycle(), Pose(-1, 4, pi / 2)
        self.assertAlmostEqual(pure_pursuit(car, pose, (0, 6)), -atan(5.8 / 5))
        self.assertAlmostEqual(stanley(car, pose, 3, (0, 6.9), pi / 2, .5), -atan(1 / 6))
        # With the front axle already on the line only the heading term remains.
        front = car.front_axle(pose)
        self.assertAlmostEqual(stanley(car, pose, 3, front, pi / 3, .5), -pi / 6)

    def test_heading_wrap_and_invalid_inputs(self):
        car = Bicycle()
        pose, _ = car.step(Pose(0, 0, radians(179)), 3, radians(30))
        self.assertAlmostEqual(degrees(pose.yaw), -177.57795858, places=6)
        for bad in (float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                car.step(Pose(0, 0), 3, bad)
        with self.assertRaises(ValueError):
            Bicycle(wheelbase=0)
        with self.assertRaises(ValueError):
            pure_pursuit(car, Pose(1, 1), (1, 1))


class StraightLineTests(unittest.TestCase):
    def setUp(self):
        self.car, self.setup = Bicycle(), Setup()

    def test_six_cases_and_symmetry(self):
        for name in CONTROLLERS:
            runs = {}
            for offset in OFFSETS:
                with self.subTest(name=name, offset=offset):
                    rows, status = simulate(name, offset, self.car, self.setup)
                    runs[offset] = rows
                    self.assertEqual(status, "finished")
                    self.assertTrue(summarize(name, rows, status, self.setup)["passed"])
                    self.assertAlmostEqual(rows[-1].rear_x_m, 36)
                    self.assertIsNone(rows[-1].applied_deg)
                    self.assertTrue(all(abs(r.applied_deg) <= 30 for r in rows[:-1]))
                    for a, b in zip(rows, rows[1:]):
                        delta_t = b.time_s - a.time_s
                        self.assertGreater(delta_t, 0)
                        self.assertLessEqual(delta_t, .1 + 1e-10)
                        self.assertAlmostEqual(hypot(b.rear_x_m - a.rear_x_m,
                                                     b.rear_y_m - a.rear_y_m), 3 * delta_t)
                    if offset:
                        self.assertLess(rows[0].applied_deg * offset, 0)
                        self.assertLess(abs(rows[-1].rear_y_m), .05)
                        self.assertLess(abs(rows[-1].yaw_deg), 1)
                    else:
                        self.assertAlmostEqual(rows[-1].time_s, 12)
                        self.assertTrue(all(r.rear_y_m == r.yaw_deg == 0 for r in rows))
                        self.assertTrue(all(r.applied_deg == 0 for r in rows[:-1]))
            for a, b in zip(runs[1], runs[-1], strict=True):
                self.assertAlmostEqual(a.rear_x_m, b.rear_x_m)
                self.assertAlmostEqual(a.rear_y_m, -b.rear_y_m)
                self.assertAlmostEqual(a.yaw_deg, -b.yaw_deg)

    def test_distinguish_first_entry_from_settling(self):
        rows, status = simulate("pure_pursuit", 1, self.car, self.setup)
        stats = summarize("pure_pursuit", rows, status, self.setup)
        self.assertLess(stats["first_entry_s"], stats["settled_s"])
        self.assertTrue(any(abs(r.rear_y_m) > .05 and r.time_s > stats["first_entry_s"]
                            for r in rows))
        self.assertTrue(all(abs(r.rear_y_m) <= .05 for r in rows if r.time_s >= stats["settled_s"]))

    def test_gate_uses_rear_axle_and_interpolates(self):
        for name in CONTROLLERS:
            # Both targets pass the gate before the rear axle does.
            short = replace(self.setup, length_m=1)
            rows, status = simulate(name, 0, self.car, short)
            self.assertEqual(status, "finished")
            self.assertGreater(rows[0].target_x_m, short.length_m)
            self.assertAlmostEqual(rows[-1].time_s, 1/3)
            self.assertEqual(len(rows), 5)

    def test_timeout_and_missed_gate_do_not_pass(self):
        for setup, reason in ((replace(self.setup, time_factor=.4), "timeout"),
                              (replace(self.setup, length_m=.15), "missed_gate")):
            for name in CONTROLLERS:
                rows, status = simulate(name, 1, self.car, setup)
                self.assertEqual(status, reason)
                self.assertFalse(summarize(name, rows, status, setup)["passed"])
                if reason == "timeout":
                    self.assertAlmostEqual(rows[-1].time_s, 4.8)


if __name__ == "__main__":
    unittest.main()
