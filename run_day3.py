"""Run independent calibration followed by the twelve paired bend trials."""
import csv
import json
from dataclasses import asdict
from math import atan, degrees, isfinite
from pathlib import Path
from statistics import fmean

from bend_sim import metrics, simulate, vehicle
from roads import geometry, make_road


ROOT = Path(__file__).resolve().parent
OUTPUT = ROOT / "results" / "day3"
SETTINGS = ROOT / "bend_study.json"
CONTROLLERS = ("pure_pursuit", "stanley")


def write_csv(path, records):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=records[0], lineterminator="\n")
        writer.writeheader()
        for row in records:
            writer.writerow({k: round(float(v), 10) if isinstance(v, float) else v
                             for k, v in row.items()})


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n",
                    encoding="utf-8", newline="\n")


def load_config():
    config = json.loads(SETTINGS.read_text(encoding="utf-8"))
    grids = config["candidates"]
    if (config["practice"] in config["roads"] or len(set(config["roads"])) != 3
            or len(config["roads"]) != 3 or config["speeds_m_s"] != [3.0, 6.0]
            or set(grids) != set(CONTROLLERS)
            or any(len(set(g)) != 5 or len(g) != 5 for g in grids.values())):
        raise ValueError("Expected a separate calibration road, 3 roads, 2 speeds and 5 trials per controller")
    return config


def calibrate(config, output):
    practice = make_road(config["practice"], **config["sampling"])
    scales = config["practice_scales"]
    trials, selected = [], {}
    for name in CONTROLLERS:
        scores = []
        for value in config["candidates"][name]:
            group = []
            for speed in config["speeds_m_s"]:
                frames, status = simulate(practice, speed, name, value, config)
                stats = metrics(frames)
                loss = None
                if status == "finished" and stats["mean_abs_rate_deg_s"] is not None:
                    loss = (stats["rmse_m"] / scales["rmse_m"]
                            + stats["mean_abs_rate_deg_s"] / scales["steer_rate_deg_s"])
                group.append(dict(controller=name, parameter=value, speed_m_s=speed,
                                  status=status, **stats, loss=loss))
            eligible = all(row["loss"] is not None and isfinite(row["loss"]) for row in group)
            mean_loss = fmean(row["loss"] for row in group) if eligible else None
            for row in group:
                row["mean_loss"] = mean_loss
            trials.extend(group)
            if eligible:
                scores.append((mean_loss, value))
        if scores:
            selected[name] = min(scores)[1]
    for row in trials:
        row["selected"] = selected.get(row["controller"]) == row["parameter"]
    write_csv(output / "practice.csv", trials)
    if len(selected) != len(CONTROLLERS):
        raise RuntimeError("Calibration failed. No complete parameter pair for both speeds.")
    if selected != config["locked_parameters"]:
        raise RuntimeError("Practice selection differs from the locked study parameters")
    write_json(output / "selected.json", selected)
    return selected


def save_road(road, output):
    info = geometry(road)
    write_csv(output / "roads" / f"{road.name}.csv", [
        dict(s_m=float(s), x_m=float(x), y_m=float(y), yaw_deg=degrees(yaw),
             curvature_per_m=float(k))
        for s, (x, y), yaw, k in zip(road.s, road.xy, road.yaw, road.curvature, strict=True)
    ])
    return info


def run(output=OUTPUT):
    config = load_config()
    car = vehicle(config)
    for folder in ("roads", "frames"):
        (output / folder).mkdir(parents=True, exist_ok=True)
    roads = {name: make_road(name, **config["sampling"])
             for name in [config["practice"], *config["roads"]]}
    road_info = [save_road(road, output) for road in roads.values()]
    for info in road_info:
        lock = atan(car.wheelbase * info["peak_curvature_per_m"])
        if lock >= car.steer_limit or info["max_spacing_m"] > config["sampling"]["spacing"] + 1e-9:
            raise ValueError(f"Road is too sharp or too coarsely sampled: {info['road']}")
        info["peak_kinematic_steer_deg"] = degrees(lock)
    write_csv(output / "geometry.csv", road_info)
    selected = calibrate(config, output)
    print("Practice selection:", selected, flush=True)
    results = []
    for key in config["roads"]:
        road = roads[key]
        for speed in config["speeds_m_s"]:
            for name in CONTROLLERS:
                value = selected[name]
                rows, status = simulate(road, speed, name, value, config)
                run_id = f"{key}_{speed:g}mps_{name}"
                write_csv(output / "frames" / f"{run_id}.csv", [asdict(r) for r in rows])
                results.append(dict(
                    run_id=run_id, road=key, speed_m_s=speed, controller=name,
                    parameter=value, status=status, steps=len(rows)-1,
                    duration_s=rows[-1].time_s, progress_m=rows[-1].progress_m,
                    finish_error_m=abs(rows[-1].signed_error_m)
                    if status in ("finished", "missed_gate") else None,
                    **metrics(rows),
                ))
                print(run_id, status, flush=True)
    write_csv(output / "summary.csv", results)
    return results


def main():
    from plot_day3 import plot

    results = run()
    if len(results) != 12 or any(row["status"] != "finished" for row in results):
        raise SystemExit("Incomplete trials retained in results/day3/summary.csv")
    plot(OUTPUT)


if __name__ == "__main__":
    main()
