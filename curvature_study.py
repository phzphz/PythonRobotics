"""Calibrate and evaluate a curvature-adaptive Pure Pursuit lookahead.

The existing controller, vehicle model, step size, roads, gate and error metric
are reused. A light-weight Road adapter only changes the distance passed to the
existing Pure Pursuit preview calculation. The original runs remain untouched.
"""
import csv
import json
from dataclasses import asdict
from math import isfinite
from pathlib import Path
from statistics import fmean

import numpy as np

from bend_sim import metrics, simulate
from compare_bends import load_trial, read_csv, read_study
from roads import make_road
from run_day3 import (CONTROLLERS, OUTPUT as BASELINE_OUTPUT, ROOT,
                      load_config as load_base_config, write_csv, write_json)

SETTINGS = ROOT / "day5_study.json"
OUTPUT = ROOT / "results" / "day5"


class CurvatureRoad:
    """Keep the base road geometry and adapt only Pure Pursuit's preview radius."""

    def __init__(self, road, gain_m, minimum_m):
        if not isfinite(gain_m) or gain_m < 0:
            raise ValueError("Curvature gain must be finite and non-negative")
        if not isfinite(minimum_m) or minimum_m <= 0:
            raise ValueError("Minimum lookahead must be finite and positive")
        self.road = road
        self.gain_m = float(gain_m)
        self.minimum_m = float(minimum_m)

    def __getattr__(self, name):
        return getattr(self.road, name)

    def lookahead(self, base_m, progress_m):
        """Reduce the nominal lookahead smoothly as absolute path curvature rises."""
        if not isfinite(base_m) or base_m <= 0:
            raise ValueError("Base lookahead must be finite and positive")
        if not isfinite(progress_m):
            raise ValueError("Road progress must be finite")
        curvature = abs(float(np.interp(progress_m, self.road.s, self.road.curvature)))
        adjusted = base_m / (1.0 + self.gain_m * curvature)
        return max(min(self.minimum_m, base_m), min(base_m, adjusted))

    def preview(self, rear, foot, radius):
        return self.road.preview(rear, foot, self.lookahead(radius, foot.s))


def load_config():
    cfg = json.loads(SETTINGS.read_text(encoding="utf-8"))
    base = load_base_config()
    if (cfg["calibration_road"] != base["practice"]
            or cfg["roads"] != base["roads"]
            or cfg["speeds_m_s"] != base["speeds_m_s"]
            or not cfg["curvature_gain_candidates_m"]
            or not all(isfinite(gain) and gain >= 0
                       for gain in cfg["curvature_gain_candidates_m"])
            or cfg["curvature_gain_candidates_m"] != sorted(set(cfg["curvature_gain_candidates_m"]))
            or cfg["curvature_gain_candidates_m"][0] != 0.0
            or cfg["baseline_parameter_m"] != base["locked_parameters"]["pure_pursuit"]
            or cfg["speed_gain_s"] != base["lookahead_gain_s"]
            or cfg["minimum_lookahead_m"] <= 0
            or cfg["minimum_lookahead_m"] > cfg["baseline_parameter_m"]
            or not isfinite(cfg["minimum_preview_intervals"])
            or cfg["minimum_preview_intervals"] < 1
            or not cfg["pilot_gain_candidates_m"]
            or cfg["pilot_gain_candidates_m"] != sorted(set(cfg["pilot_gain_candidates_m"]))
            or not all(isfinite(gain) and gain >= 0 for gain in cfg["pilot_gain_candidates_m"])
            or set(cfg["score_scales"]) != {"rmse_m", "steer_rate_deg_s"}
            or not all(isfinite(v) and v > 0 for v in cfg["score_scales"].values())):
        raise ValueError("The day-five study must preserve the baseline roads and settings")
    return cfg


def nominal_lookahead(speed, cfg):
    if not isfinite(speed) or speed <= 0:
        raise ValueError("Speed must be positive and finite")
    return cfg["baseline_parameter_m"] + speed * cfg["speed_gain_s"]


def score(result, cfg):
    if result["status"] != "finished" or result["mean_abs_rate_deg_s"] is None:
        return None
    scale = cfg["score_scales"]
    return (result["rmse_m"] / scale["rmse_m"]
            + result["mean_abs_rate_deg_s"] / scale["steer_rate_deg_s"])


def minimum_for(speed, nominal_m, cfg, base, *, pilot=False):
    if pilot:
        return min(nominal_m, cfg["minimum_lookahead_m"])
    return min(nominal_m, max(cfg["minimum_lookahead_m"],
                              cfg["minimum_preview_intervals"] *
                              base["vehicle"]["step_s"] * speed))


def calibrate(cfg, output, *, pilot=False):
    """Select one gain on practice at both speeds, preserving a first pilot sweep."""
    base = load_base_config()
    road = make_road(cfg["calibration_road"], **base["sampling"])
    gains = (cfg["pilot_gain_candidates_m"] if pilot
             else cfg["curvature_gain_candidates_m"])
    records, candidates = [], []
    for gain in gains:
        group = []
        for speed in cfg["speeds_m_s"]:
            nominal = nominal_lookahead(speed, cfg)
            floor = minimum_for(speed, nominal, cfg, base, pilot=pilot)
            wrapped = CurvatureRoad(road, gain, floor)
            frames, status = simulate(
                wrapped, speed, "pure_pursuit", cfg["baseline_parameter_m"], base)
            result = dict(curvature_gain_m=gain, speed_m_s=speed, status=status,
                          minimum_lookahead_m=floor, **metrics(frames))
            result["loss"] = score(result, cfg)
            group.append(result)
        eligible = all(r["loss"] is not None and isfinite(r["loss"]) for r in group)
        average = fmean(r["loss"] for r in group) if eligible else None
        for r in group:
            r["mean_loss"] = average
        records.extend(group)
        if eligible:
            candidates.append((average, gain))
    if not candidates:
        write_csv(output / ("pilot.csv" if pilot else "practice.csv"), records)
        raise RuntimeError("No curvature gain completed both calibration speeds")
    selected = min(candidates)[1]
    for row in records:
        row["selected"] = row["curvature_gain_m"] == selected
    write_csv(output / ("pilot.csv" if pilot else "practice.csv"), records)
    if not pilot:
        write_json(output / "selected.json", {"curvature_gain_m": selected})
    return selected, records


def write_lookahead(folder, road, frames, speed, gain, cfg):
    base = load_base_config()
    base_m = nominal_lookahead(speed, cfg)
    floor = minimum_for(speed, base_m, cfg, base)
    wrapped = CurvatureRoad(road, gain, floor)
    rows = []
    for frame in frames[:-1]:
        curvature = abs(float(np.interp(frame.progress_m, road.s, road.curvature)))
        rows.append(dict(time_s=frame.time_s, progress_m=frame.progress_m,
                         curvature_per_m=curvature, minimum_m=floor, nominal_m=base_m,
                         adapted_m=wrapped.lookahead(base_m, frame.progress_m)))
    return rows


def run(output=OUTPUT):
    cfg = load_config()
    base = load_base_config()
    output.mkdir(parents=True, exist_ok=True)
    (output / "frames").mkdir(exist_ok=True)
    pilot_gain, pilot = calibrate(cfg, output, pilot=True)
    print("Pilot gain", pilot_gain, "with a fixed distance floor", flush=True)
    gain, practice = calibrate(cfg, output)
    print("Final gain", gain, "with a two-control-interval floor", flush=True)
    if gain != cfg["locked_curvature_gain_m"]:
        raise RuntimeError("Practice selection differs from the locked curvature gain")
    roads = {name: make_road(name, **base["sampling"]) for name in cfg["roads"]}
    summary, lookahead = [], []
    for name in cfg["roads"]:
        for speed in cfg["speeds_m_s"]:
            key = (name, float(speed), "curvature_pure_pursuit")
            nominal = nominal_lookahead(speed, cfg)
            floor = minimum_for(speed, nominal, cfg, base)
            wrapped = CurvatureRoad(roads[name], gain, floor)
            frames, status = simulate(
                wrapped, speed, "pure_pursuit", cfg["baseline_parameter_m"], base)
            run_id = f"{name}_{speed:g}mps_curvature_pure_pursuit"
            write_csv(output / "frames" / f"{run_id}.csv", [asdict(f) for f in frames])
            item = dict(run_id=run_id, road=name, speed_m_s=speed,
                        controller="curvature_pure_pursuit", status=status,
                        curvature_gain_m=gain,
                        nominal_lookahead_m=nominal,
                        minimum_lookahead_m=floor,
                        steps=len(frames)-1, duration_s=frames[-1].time_s,
                        progress_m=frames[-1].progress_m,
                        finish_error_m=abs(frames[-1].signed_error_m)
                        if status in ("finished", "missed_gate") else None,
                        **metrics(frames))
            summary.append(item)
            for trace in write_lookahead(output, roads[name], frames, speed, gain, cfg):
                lookahead.append(dict(run_id=run_id, road=name, speed_m_s=speed, **trace))
            print(run_id, status, flush=True)
    write_csv(output / "summary.csv", summary)
    write_csv(output / "lookahead.csv", lookahead)
    pairs = compare(output, base_folder=BASELINE_OUTPUT, destination=output)
    return summary, practice, pairs


def compare(output=OUTPUT, base_folder=BASELINE_OUTPUT, destination=OUTPUT):
    """Recompute paired baseline/adaptive/Stanley metrics from saved frame files."""
    cfg, base = load_config(), load_base_config()
    roads, baseline = read_study(base_folder, base)
    records = read_csv(output / "summary.csv")
    expected = {(r, float(v)) for r in cfg["roads"] for v in cfg["speeds_m_s"]}
    if {(r["road"], float(r["speed_m_s"])) for r in records} != expected or len(records) != 6:
        raise ValueError("Missing or duplicate adaptive trial")
    selected = json.loads((output / "selected.json").read_text(encoding="utf-8"))
    if selected != {"curvature_gain_m": cfg["locked_curvature_gain_m"]}:
        raise ValueError("Selected curvature gain differs from the locked study setting")
    results = []
    for row in records:
        name, speed = row["road"], float(row["speed_m_s"])
        if (row["status"] != "finished"
                or float(row["curvature_gain_m"]) != selected["curvature_gain_m"]
                or row["run_id"] != f"{name}_{speed:g}mps_curvature_pure_pursuit"):
            raise ValueError(f"Incomplete or unexpected adaptive trial for {name} at {speed:g} m/s")
        trial = load_trial(output, row, roads[name])
        reference = baseline[name, speed, "pure_pursuit"]
        stanley = baseline[name, speed, "stanley"]
        results.append(dict(
            road=name, speed_m_s=speed, curvature_gain_m=float(row["curvature_gain_m"]),
            baseline_rmse_m=reference.measures()["rmse_m"],
            adaptive_rmse_m=trial.measures()["rmse_m"],
            rmse_change_m=trial.measures()["rmse_m"]-reference.measures()["rmse_m"],
            rmse_change_pct=100*(trial.measures()["rmse_m"]/
                                 reference.measures()["rmse_m"]-1),
            baseline_rate_deg_s=reference.rate,
            adaptive_rate_deg_s=trial.rate,
            rate_change_pct=100*(trial.rate/reference.rate-1),
            baseline_deg_m=reference.rate/speed,
            adaptive_deg_m=trial.rate/speed,
            stanley_rmse_m=stanley.measures()["rmse_m"],
            stanley_rate_deg_s=stanley.rate,
            stanley_deg_m=stanley.rate/speed,
            baseline_peak_abs_m=abs(reference.measures()["peak_error_m"]),
            baseline_peak_progress_m=reference.measures()["peak_progress_m"],
            adaptive_peak_abs_m=abs(trial.measures()["peak_error_m"]),
            adaptive_peak_progress_m=trial.measures()["peak_progress_m"],
            baseline_status="finished", adaptive_status=row["status"],
        ))
    if {(r["road"], float(r["speed_m_s"])) for r in results} != expected:
        raise ValueError("Incomplete paired comparison")
    write_csv(destination / "comparisons.csv", results)
    return results


if __name__ == "__main__":
    trials, practice, comparisons = run()
    if len(trials) != 6 or any(r["status"] != "finished" for r in trials):
        raise SystemExit("Incomplete trials are recorded in results/day5/summary.csv")
    print("Candidate runs", len(practice), "formal adaptive trials", len(trials), flush=True)
