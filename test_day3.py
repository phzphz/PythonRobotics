"""Geometry, finish conditions, calibration and reproducibility of the bend study."""
import csv
import json
from itertools import product
from math import atan, hypot, pi
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from bend_sim import metrics, simulate, vehicle
from roads import Road, geometry, make_road
from run_day3 import CONTROLLERS, calibrate, load_config, run
from sensitivity import ArcStep
from tracking import Pose


class RoadTests(unittest.TestCase):
    def test_arc_endpoints_and_maximum_lock(self):
        cfg = load_config()
        car = vehicle(cfg)
        arc = make_road("arc")
        np.testing.assert_allclose(arc.xy[-1], [27, 33], atol=1e-9)
        self.assertAlmostEqual(arc.length, 30 + 15 * pi / 2, places=3)
        self.assertAlmostEqual(arc.yaw[-1], pi / 2)
        for name in [cfg["practice"], *cfg["roads"]]:
            road = make_road(name)
            stats = geometry(road)
            self.assertLess(atan(car.wheelbase * stats["peak_curvature_per_m"]), car.steer_limit)
            self.assertLessEqual(stats["max_spacing_m"], 0.100001)
            self.assertGreater(stats["min_spacing_m"], 0.099)
            self.assertTrue(np.all(np.diff(road.s) > 0))
            self.assertAlmostEqual(road.curvature[0], 0)
            self.assertAlmostEqual(road.curvature[-1], 0)
        self.assertAlmostEqual(make_road("lane_changes").xy[-1, 1], 3.5)
        bend = make_road("s_bend")
        self.assertAlmostEqual(bend.yaw.max(), pi / 3)
        self.assertLess(bend.curvature.min(), 0)
        self.assertGreater(bend.curvature.max(), 0)
        self.assertAlmostEqual(bend.yaw[-1], 0)

    def test_projection_and_lookahead_between_samples(self):
        road = Road("north", [(0, 0), (0, 5), (0, 10)], [pi/2]*3, [0]*3, 5)
        rear = Pose(-.6, 4.75, pi/2)
        p = road.project((rear.x, rear.y))
        self.assertAlmostEqual(p.error, .6)
        self.assertAlmostEqual(p.s, 4.75)
        np.testing.assert_allclose(road.preview(rear, p, 1.0), [0, 5.55], atol=1e-10)
        self.assertAlmostEqual(road.project((.6, 4.75)).error, -.6)
        self.assertAlmostEqual(road.project((0, 12)).s, 10)
        self.assertAlmostEqual(road.project((0, 12), extended=True).s, 12)
        np.testing.assert_allclose(road.preview(Pose(0, 9.7, pi/2),
                                               road.project((0, 9.7)), 1.6),
                                   [0, 11.3], atol=1e-10)

    def test_projection_is_independent_of_straight_sampling(self):
        for spacing in (.05, .1, .4):
            road = make_road("arc", spacing=spacing)
            p = road.project((7.353, -.82))
            self.assertAlmostEqual(p.s, 7.353)
            self.assertAlmostEqual(p.error, -.82)
            self.assertAlmostEqual(road.project((26.7, 26)).error, .3)


class ExperimentTests(unittest.TestCase):
    def test_held_steering_follows_a_quarter_circle(self):
        car = ArcStep(dt=5)
        radius = 10.0
        for sign in (-1, 1):
            steer = sign * atan(car.wheelbase / radius)
            pose, applied = car.step(Pose(0, 0), pi, steer)
            self.assertAlmostEqual(applied, steer)
            self.assertAlmostEqual(pose.x, radius)
            self.assertAlmostEqual(pose.y, sign * radius)
            self.assertAlmostEqual(pose.yaw, sign * pi / 2)
        straight, _ = car.step(Pose(0, 0), 3.0, 0, duration=0.1)
        self.assertAlmostEqual(straight.x, .3)
        self.assertEqual(straight.y, 0)

    def test_arc_integration_stops_on_the_actual_finish_line(self):
        road = make_road("arc")
        cfg = load_config()
        rows, status = simulate(road, 6, "stanley", .5, cfg, model=ArcStep())
        self.assertEqual(status, "finished")
        self.assertLess(rows[-2].rear_y_m, 33)
        self.assertAlmostEqual(rows[-1].rear_y_m, 33, places=9)
        self.assertLess(abs(rows[-1].rear_x_m - 27), cfg["limits"]["finish_tolerance_m"])
        self.assertLess(rows[-1].time_s - rows[-2].time_s, .1)

    def test_time_gate_and_numeric_failures(self):
        road = make_road("s_bend")
        for key, threshold, expected in (
                ("time_factor", .21, "timeout"), ("off_path_m", .001, "off_path"),
                ("finish_tolerance_m", .001, "missed_gate")):
            cfg = load_config()
            cfg["limits"][key] = threshold
            rows, status = simulate(road, 6, "stanley", .5, cfg)
            self.assertEqual(status, expected)
            self.assertIsNone(rows[-1].applied_deg)
            if status == "timeout":
                self.assertAlmostEqual(rows[-1].time_s, .21 * road.length / 6)
        with patch("bend_sim.steering", return_value=(float("nan"), (0, 0))):
            rows, status = simulate(road, 3, "stanley", .5, load_config())
            self.assertEqual(status, "non_finite")
            self.assertIsNone(metrics(rows)["mean_abs_rate_deg_s"])

    def test_scoring_excludes_terminal_state_from_angle_rate(self):
        from bend_sim import Frame
        frames = [Frame(t, 0, 0, 0, 3, 0, 0, 0, y, 0, applied_deg=a, command_deg=a)
                  for t, y, a in [(0, .03, 0), (.1, .04, 2), (.2, 0, 1), (.215, 0, None)]]
        self.assertAlmostEqual(metrics(frames)["rmse_m"], .025)
        self.assertAlmostEqual(metrics(frames)["mean_abs_rate_deg_s"], 15.0)

    def test_practice_lock_prevents_formal_run_with_changed_winner(self):
        cfg = load_config()
        cfg["locked_parameters"]["pure_pursuit"] = 100
        with TemporaryDirectory() as temp, self.assertRaisesRegex(RuntimeError, "locked"):
            calibrate(cfg, Path(temp))

    def test_experiment_outputs(self):
        cfg = load_config()
        with TemporaryDirectory() as temp:
            root = Path(temp)
            summary = run(root)
            expected = set(product(cfg["roads"], cfg["speeds_m_s"], CONTROLLERS))
            self.assertEqual(len(summary), 12)
            self.assertEqual({(r["road"], r["speed_m_s"], r["controller"])
                              for r in summary}, expected)
            selected = json.loads((root / "selected.json").read_text())
            with (root / "practice.csv").open(encoding="utf-8") as stream:
                practice = list(csv.DictReader(stream))
            self.assertEqual(len(practice), 20)
            for name in CONTROLLERS:
                eligible = [(float(r["mean_loss"]), float(r["parameter"]))
                            for r in practice if r["controller"] == name and r["mean_loss"]]
                self.assertEqual(min(eligible)[1], selected[name])
            for result in summary:
                self.assertEqual(result["status"], "finished")
                self.assertEqual(result["parameter"], selected[result["controller"]])
                path = root / "frames" / (result["run_id"] + ".csv")
                with path.open(encoding="utf-8") as stream:
                    frames = list(csv.DictReader(stream))
                self.assertEqual(len(frames), result["steps"] + 1)
                self.assertEqual(frames[-1]["applied_deg"], "")
                road = make_road(result["road"])
                self.assertAlmostEqual(float(frames[-1]["progress_m"]), road.length, places=7)
                for r in frames[:-1]:
                    self.assertEqual(float(r["speed_m_s"]), result["speed_m_s"])
                    self.assertLessEqual(abs(float(r["applied_deg"])), 30)
                    if result["controller"] == "pure_pursuit":
                        distance = hypot(float(r["target_x_m"]) - float(r["rear_x_m"]),
                                         float(r["target_y_m"]) - float(r["rear_y_m"]))
                        self.assertAlmostEqual(distance, selected["pure_pursuit"]
                                               + result["speed_m_s"] * cfg["lookahead_gain_s"])
