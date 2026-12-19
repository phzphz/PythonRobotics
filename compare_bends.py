"""Paired comparisons from the recorded rear axle poses and applied steering."""
import csv
from dataclasses import dataclass
from itertools import product
from math import isclose

import numpy as np

from roads import Road
from run_day3 import CONTROLLERS, OUTPUT, ROOT, load_config, write_csv

DESTINATION = ROOT / "results" / "day4"


def read_csv(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def column(rows, key):
    values = np.array([float(row[key]) for row in rows])
    if not np.all(np.isfinite(values)):
        raise ValueError(f"Non-finite values in {key}")
    return values


def rms(values):
    return float(np.sqrt(np.mean(np.square(values))))


@dataclass
class Trial:
    time: np.ndarray
    xy: np.ndarray
    yaw: np.ndarray
    progress: np.ndarray
    error: np.ndarray
    steer: np.ndarray
    speed: float

    @property
    def peak(self):
        return int(np.argmax(np.abs(self.error)))

    @property
    def rate(self):
        # The finish sample has no steering command. Its time is not part of the rate.
        return float(np.abs(np.diff(self.steer)).sum() / (self.time[-2] - self.time[0]))

    def measures(self):
        return dict(rmse_m=rms(self.error), mean_abs_rate_deg_s=self.rate,
                    change_deg_m=self.rate / self.speed,
                    peak_error_m=float(self.error[self.peak]),
                    peak_progress_m=float(self.progress[self.peak]))


def index_runs(rows, config):
    expected = set(product(config["roads"], config["speeds_m_s"], CONTROLLERS))
    index = {}
    for row in rows:
        key = name, speed, controller = row["road"], float(row["speed_m_s"]), row["controller"]
        if key not in expected or key in index:
            raise ValueError(f"Unexpected or duplicate run {key}")
        if row["status"] != "finished":
            raise ValueError(f"Incomplete pair at {key} ({row['status']})")
        if (row["run_id"] != f"{name}_{speed:g}mps_{controller}"
                or float(row["parameter"]) != config["locked_parameters"][controller]):
            raise ValueError(f"Run identifier or locked parameter mismatch at {key}")
        index[key] = row
    if index.keys() != expected:
        raise ValueError(f"Missing runs {sorted(expected - index.keys())}")
    return index


def load_trial(folder, item, road):
    run_id = item["run_id"]
    frames = read_csv(folder / "frames" / f"{run_id}.csv")
    speed = float(item["speed_m_s"])
    if len(frames) != int(item["steps"]) + 1 or len(frames) < 3 or frames[-1]["applied_deg"]:
        raise ValueError(f"Incorrect frame count or final steering sample in {run_id}")
    trial = Trial(column(frames, "time_s"),
                  np.column_stack([column(frames, k) for k in ("rear_x_m", "rear_y_m")]),
                  np.deg2rad(column(frames, "yaw_deg")), column(frames, "progress_m"),
                  column(frames, "signed_error_m"), column(frames[:-1], "applied_deg"), speed)
    if (trial.time[0] != 0 or np.any(np.diff(trial.time) <= 0)
            or not np.all(column(frames, "speed_m_s") == speed)
            or not np.allclose(trial.xy[0], road.xy[0], atol=1e-8)
            or not isclose(trial.yaw[0], road.yaw[0], abs_tol=1e-8)
            or np.any(np.diff(trial.progress) <= 0)
            or not isclose(trial.progress[-1], road.length, abs_tol=1e-7)):
        raise ValueError(f"Unexpected time, speed, starting pose or progress in {run_id}")
    check = {"rmse_m": rms(trial.error), "mean_abs_rate_deg_s": trial.rate,
             "max_abs_error_m": abs(trial.error[trial.peak]), "duration_s": trial.time[-1]}
    for field, value in check.items():
        if not isclose(value, float(item[field]), abs_tol=1e-8):
            raise ValueError(f"{field} disagrees with the frames for {run_id}")
    return trial


def read_study(folder, cfg):
    index = index_runs(read_csv(folder / "summary.csv"), cfg)
    roads, trials = {}, {}
    for name in cfg["roads"]:
        data = read_csv(folder / "roads" / f"{name}.csv")
        points = np.column_stack([column(data, k) for k in ("x_m", "y_m")])
        roads[name] = Road(name, points, np.deg2rad(column(data, "yaw_deg")),
                           column(data, "curvature_per_m"), cfg["sampling"]["exit_m"])
    for key, item in index.items():
        trials[key] = load_trial(folder, item, roads[key[0]])
    return roads, trials


def compare_speeds(low, high):
    if not 0 < low.speed < high.speed:
        raise ValueError("Expected increasing speeds")
    row = dict(low_m_s=low.speed, high_m_s=high.speed)
    first, second = low.measures(), high.measures()
    for field in ("rmse_m", "mean_abs_rate_deg_s", "change_deg_m"):
        row["low_" + field] = first[field]
        row["high_" + field] = second[field]
        row["delta_" + field] = second[field] - first[field]
    return row


def arc_window(road, cfg):
    start = cfg["sampling"]["entry"]
    third = (road.length - road.exit_m - start) / 3
    return start + third, start + 2 * third


def axle_comparison(trial, road, cfg):
    """Use the same timestamps for both axles, selected by rear progress."""
    start, end = arc_window(road, cfg)
    mask = (trial.progress >= start) & (trial.progress <= end)
    if not mask.any():
        raise ValueError("No samples in the middle third of the turn")
    angle = trial.yaw[mask]
    tangent = np.column_stack((np.cos(angle), np.sin(angle)))
    front = trial.xy[mask] + cfg["vehicle"]["wheelbase_m"] * tangent
    front_error = np.array([road.project(point).error for point in front])
    rear_error = trial.error[mask]
    return dict(start_m=start, end_m=end, samples=int(mask.sum()),
                rear_mean_m=float(rear_error.mean()), rear_rmse_m=rms(rear_error),
                front_mean_m=float(front_error.mean()), front_rmse_m=rms(front_error))


def analyse(folder=OUTPUT, destination=DESTINATION):
    cfg = load_config()
    roads, trials = read_study(folder, cfg)
    pairs, effects, axles = [], [], []
    for name in cfg["roads"]:
        for speed in cfg["speeds_m_s"]:
            pair = dict(road=name, speed_m_s=speed)
            for controller in CONTROLLERS:
                trial = trials[name, speed, controller]
                pair.update({f"{controller}_{k}": v for k, v in trial.measures().items()})
                if name == "arc":
                    axles.append(dict(speed_m_s=speed, controller=controller,
                                      **axle_comparison(trial, roads[name], cfg)))
            pairs.append(pair)
        for controller in CONTROLLERS:
            low, high = [trials[name, v, controller] for v in cfg["speeds_m_s"]]
            effects.append(dict(road=name, controller=controller, **compare_speeds(low, high)))
    destination.mkdir(parents=True, exist_ok=True)
    for stem, rows in (("pairs", pairs), ("speed_effects", effects), ("arc_axles", axles)):
        write_csv(destination / (stem + ".csv"), rows)
    return roads, trials, pairs, axles


if __name__ == "__main__":
    analyse()
