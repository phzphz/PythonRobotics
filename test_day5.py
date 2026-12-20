"""Unit tests for the curvature-adaptive Pure Pursuit extension."""
import csv
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from bend_sim import metrics, simulate
from curvature_study import (CurvatureRoad, OUTPUT, SETTINGS, load_config,
                             minimum_for, nominal_lookahead, run)
from roads import make_road
from run_day3 import load_config as load_base_config


class CurvatureTests(unittest.TestCase):
    def test_zero_gain_is_the_locked_baseline_exactly(self):
        study, base = load_config(), load_base_config()
        road = make_road("s_bend", **base["sampling"])
        standard, status_a = simulate(road, 6.0, "pure_pursuit",
                                      study["baseline_parameter_m"], base)
        wrapped = CurvatureRoad(road, 0.0, .7)
        candidate, status_b = simulate(wrapped, 6.0, "pure_pursuit",
                                       study["baseline_parameter_m"], base)
        self.assertEqual(status_a, status_b)
        self.assertEqual(standard, candidate)
        self.assertAlmostEqual(standard[0].target_x_m, candidate[0].target_x_m)
        self.assertAlmostEqual(standard[0].target_y_m, candidate[0].target_y_m)
        self.assertAlmostEqual(metrics(standard)["rmse_m"], metrics(candidate)["rmse_m"])

    def test_lookahead_uses_local_absolute_curvature_and_floor(self):
        road = make_road("arc")
        wrapped = CurvatureRoad(road, 16., .7)
        base = 1.6
        self.assertEqual(wrapped.lookahead(base, 0.0), base)
        progress = 20.0
        expected_k = abs(float(np.interp(progress, road.s, road.curvature)))
        expected = max(.7, base/(1+16*expected_k))
        self.assertAlmostEqual(wrapped.lookahead(base, progress), expected)
        self.assertEqual(CurvatureRoad(road, 100., .7).lookahead(base, progress), .7)
        # Left/right curvature changes sign. Absolute magnitude gives equal preview.
        curve = make_road("s_bend")
        positive = float(curve.s[np.argmax(curve.curvature)])
        negative = float(curve.s[np.argmin(curve.curvature)])
        adapt = CurvatureRoad(curve, 10., .65)
        self.assertAlmostEqual(adapt.lookahead(base, positive),
                               adapt.lookahead(base, negative), places=4)

    def test_speed_floor_means_two_updates_ahead(self):
        cfg, base = load_config(), load_base_config()
        for speed in (3., 6.):
            nominal = nominal_lookahead(speed, cfg)
            minimum = minimum_for(speed, nominal, cfg, base)
            self.assertGreaterEqual(minimum, 2 * speed * base["vehicle"]["step_s"])
            self.assertLessEqual(minimum, nominal)
        self.assertAlmostEqual(minimum_for(3., 1.3, cfg, base), .7)
        self.assertAlmostEqual(minimum_for(6., 1.6, cfg, base), 1.2)

    def test_invalid_gain_and_inputs_fail_clearly(self):
        road = make_road("arc")
        for gain, floor in ((-1., .7), (float("nan"), .7), (0., 0.)):
            with self.subTest(gain=gain, floor=floor), self.assertRaises(ValueError):
                CurvatureRoad(road, gain, floor)
        wrapped = CurvatureRoad(road, 2., .7)
        for base, progress in ((0., 2.), (1., float("nan"))):
            with self.subTest(base=base, progress=progress), self.assertRaises(ValueError):
                wrapped.lookahead(base, progress)

    def test_two_speed_calibration_and_six_holdout_trials(self):
        with TemporaryDirectory() as temp:
            output = Path(temp)
            trials, practice, paired = run(output)
            config = load_config()
            self.assertEqual(len(trials), 6)
            self.assertEqual(len(practice), 22)
            self.assertEqual(len(paired), 6)
            with (output/"pilot.csv").open(encoding="utf8") as stream:
                self.assertEqual(len(list(csv.DictReader(stream))), 18)
            selected = json.loads((output/"selected.json").read_text(encoding="utf8"))
            self.assertEqual(selected["curvature_gain_m"], config["locked_curvature_gain_m"])
            with (output/"practice.csv").open(encoding="utf8") as stream:
                rows = list(csv.DictReader(stream))
            eligible = [(float(r["mean_loss"]), float(r["curvature_gain_m"]))
                        for r in rows if r["speed_m_s"] == "3.0"]
            self.assertEqual(min(eligible)[1], selected["curvature_gain_m"])
            self.assertTrue(all(row["status"] == "finished" for row in trials))
            self.assertTrue(all(row["baseline_status"] == row["adaptive_status"] == "finished"
                                for row in paired))
            with (output/"lookahead.csv").open(encoding="utf8") as stream:
                self.assertEqual(len(list(csv.DictReader(stream))),
                                 sum(int(r["steps"]) for r in trials))
            self.assertTrue((OUTPUT/"summary.csv").is_file())


if __name__ == "__main__":
    unittest.main()
