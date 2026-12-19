"""Checks for paired data, steering normalisation and the front axle diagnostic."""
import unittest
from copy import deepcopy
from math import pi

import numpy as np

from compare_bends import (Trial, axle_comparison, compare_speeds, index_runs, read_csv)
from roads import Road
from run_day3 import OUTPUT, load_config


class ComparisonTests(unittest.TestCase):
    def test_rejects_invalid_pairs_even_if_the_row_count_matches(self):
        rows = read_csv(OUTPUT / "summary.csv")
        cfg = load_config()
        self.assertEqual(index_runs(rows, cfg), index_runs(rows[::-1], cfg))
        for field, value in (("status", "missed_gate"), ("parameter", "10"), ("run_id", "other")):
            bad = deepcopy(rows)
            bad[0][field] = value
            with self.subTest(field=field), self.assertRaises(ValueError):
                index_runs(bad, cfg)
        for bad in (rows[:-1], rows[1:]+[rows[1]]):
            with self.assertRaises(ValueError):
                index_runs(bad, cfg)

    def test_same_turn_per_metre_at_double_speed(self):
        # The last 0.3 m ends the run without adding a fourth steering command.
        def trial(speed):
            progress = np.array([0., 1., 2., 2.3])
            return Trial(progress / speed, np.column_stack((progress, np.zeros(4))),
                         np.zeros(4), progress, np.array([.03, -.04, 0., 0.]),
                         np.array([0., -2., 1.]), speed)
        low, high = trial(3), trial(6)
        result = compare_speeds(low, high)
        self.assertAlmostEqual(result["low_rmse_m"], .025)
        self.assertAlmostEqual(result["low_mean_abs_rate_deg_s"], 7.5)
        self.assertAlmostEqual(result["high_mean_abs_rate_deg_s"], 15.)
        self.assertAlmostEqual(result["low_change_deg_m"], 2.5)
        self.assertAlmostEqual(result["delta_change_deg_m"], 0.)
        self.assertAlmostEqual(low.measures()["peak_error_m"], -.04)
        self.assertAlmostEqual(low.measures()["peak_progress_m"], 1.)
        with self.assertRaises(ValueError):
            compare_speeds(high, low)

    def test_axle_geometry_and_common_time_window(self):
        # A northbound path with two rear positions 0.1 m to its left.
        cfg = load_config()
        road = Road("north", [(0., 0.), (0., 60.)], [pi/2, pi/2], [0., 0.], 18)
        s = np.array([20., 21.9, 23., 31., 32.1, 34.])
        x = np.array([-1., -1., -.1, -.1, -1., -1.])
        yaw = np.full(len(s), pi/2 - np.arcsin(.3 / 2.9))
        trial = Trial(s/3, np.column_stack((x, s)), yaw, s, -x, np.zeros(5), 3.)
        data = axle_comparison(trial, road, cfg)
        self.assertEqual(data["samples"], 2)
        self.assertAlmostEqual(data["rear_mean_m"], .1)
        self.assertAlmostEqual(data["front_mean_m"], -.2)
        self.assertAlmostEqual(data["front_rmse_m"], .2)
