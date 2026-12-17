"""Run the six Day 2 straight-line checks. All steering inputs are in radians."""

import csv
import json
from dataclasses import asdict, dataclass
from math import ceil, degrees, isfinite, sqrt
from pathlib import Path

from tracking import Bicycle, Pose, pure_pursuit, stanley


OUTPUT = Path(__file__).resolve().parent / "results" / "day2"
CONTROLLERS = ("pure_pursuit", "stanley")
OFFSETS = (1.0, 0.0, -1.0)


@dataclass(frozen=True)
class Setup:
    speed_m_s: float = 3.0
    length_m: float = 36.0
    lookahead_base_m: float = 2.0
    lookahead_gain_s: float = 0.1
    stanley_gain_per_s: float = 0.5
    finish_tolerance_m: float = 0.5
    time_factor: float = 1.5
    band_m: float = 0.05
    tail_s: float = 2.0
    tail_yaw_deg: float = 1.0
    crossing_deadband_m: float = 0.01


@dataclass(frozen=True)
class Sample:
    time_s: float
    rear_x_m: float
    rear_y_m: float
    yaw_deg: float
    speed_m_s: float
    target_x_m: float | None = None
    command_deg: float | None = None
    applied_deg: float | None = None


def steering(name: str, car: Bicycle, pose: Pose, setup: Setup) -> tuple[float, float]:
    """Use the analytic line y=0. It extends past the finish for both controllers."""
    speed = setup.speed_m_s
    if name == "pure_pursuit":
        radius = setup.lookahead_base_m + setup.lookahead_gain_s * speed
        # Forward intersection of the lookahead circle with the line.
        # Outside the circle, aim one lookahead ahead of the rear projection.
        dx = sqrt(radius**2 - pose.y**2) if abs(pose.y) < radius else radius
        target_x = pose.x + dx
        command = pure_pursuit(car, pose, (target_x, 0.0))
    elif name == "stanley":
        target_x, _ = car.front_axle(pose)
        command = stanley(car, pose, speed, (target_x, 0.0), 0.0, setup.stanley_gain_per_s)
    else:
        raise ValueError(f"Unknown controller {name}")
    return command, target_x


def simulate(name: str, offset: float, car: Bicycle, setup: Setup):
    """Each row holds a state and the input for its next interval. Last row is state only."""
    speed = setup.speed_m_s
    if not all(isfinite(v) and v > 0 for v in (speed, setup.length_m, setup.time_factor)):
        raise ValueError("Straight-line checks need positive speed, length and time budget")
    pose = Pose(0.0, offset)
    rows = []
    status = "timeout"
    time = 0.0
    deadline = setup.time_factor * setup.length_m / speed
    for i in range(ceil(deadline / car.dt)):
        if time >= deadline:
            break
        command, tx = steering(name, car, pose, setup)
        if not all(isfinite(v) for v in (command, tx, pose.x, pose.y, pose.yaw)):
            status = "non_finite"
            break
        step_dt = min(car.dt, deadline - time)
        after, applied = car.step(pose, speed, command, duration=step_dt)
        rows.append(Sample(time, pose.x, pose.y, degrees(pose.yaw), speed,
                           tx, degrees(command), degrees(applied)))
        if pose.x < setup.length_m <= after.x + 1e-12 and after.x > pose.x:
            # Interpolate the actual rear-axle crossing, even between two samples.
            fraction = min(1.0, (setup.length_m - pose.x) / (after.x - pose.x))
            interval = fraction * step_dt
            end, _ = car.step(pose, speed, command, duration=interval)
            pose = Pose(setup.length_m, end.y, end.yaw)
            time += interval
            status = "finished" if abs(end.y) <= setup.finish_tolerance_m else "missed_gate"
            break
        pose = after
        time = min(deadline, (i + 1) * car.dt)
    rows.append(Sample(time, pose.x, pose.y, degrees(pose.yaw), speed))
    return rows, status


def settling_time(rows, band_m):
    """First sampled time after the last excursion outside the band."""
    last_outside = max((i for i, r in enumerate(rows) if abs(r.rear_y_m) > band_m), default=-1)
    return rows[last_outside + 1].time_s if last_outside + 1 < len(rows) else None


def crossings(rows, deadband_m):
    """Count side changes only when both sides exceed the noise band."""
    sides = [r.rear_y_m > 0 for r in rows if abs(r.rear_y_m) > deadband_m]
    return sum(a != b for a, b in zip(sides, sides[1:]))


def summarize(name, rows, status, setup):
    start, end = rows[0], rows[-1]
    y0 = start.rear_y_m
    tail = [r for r in rows if r.time_s >= end.time_s - setup.tail_s - 1e-10]
    max_error = max(abs(r.rear_y_m) for r in tail)
    max_heading = max(abs(r.yaw_deg) for r in tail)
    if y0 == 0:
        correct = all(abs(r.rear_y_m) < 1e-10 and abs(r.yaw_deg) < 1e-10 and
                      abs(r.applied_deg or 0.0) < 1e-10 for r in rows)
    else:
        correct = start.applied_deg is not None and start.applied_deg * y0 < 0
    passed = (status == "finished" and correct and end.time_s >= setup.tail_s
              and max_error <= setup.band_m and max_heading <= setup.tail_yaw_deg)
    direction = (y0 > 0) - (y0 < 0)
    return dict(
        controller=name, offset_m=y0, status=status, passed=passed, steps=len(rows) - 1,
        finish_s=end.time_s if status == "finished" else None,
        first_command_deg=start.command_deg, first_applied_deg=start.applied_deg,
        limited_steps=sum(abs(r.command_deg - r.applied_deg) > 1e-9 for r in rows[:-1]),
        first_entry_s=next((r.time_s for r in rows if abs(r.rear_y_m) <= setup.band_m), None),
        settled_s=settling_time(rows, setup.band_m) if status == "finished" else None,
        peak_overshoot_m=max(0.0, max(-direction * r.rear_y_m for r in rows)),
        crossings=crossings(rows, setup.crossing_deadband_m),
        final_y_m=end.rear_y_m, tail_max_abs_y_m=max_error, tail_max_abs_yaw_deg=max_heading,
    )


def save_csv(path, records):
    with path.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=records[0].keys(), lineterminator="\n")
        writer.writeheader()
        for values in records:
            writer.writerow({k: round(v, 10) if isinstance(v, float) else v
                             for k, v in values.items()})


def run(output=OUTPUT):
    car, setup = Bicycle(), Setup()
    output.mkdir(exist_ok=True, parents=True)
    settings = dict(wheelbase_m=car.wheelbase, dt_s=car.dt, max_steer_deg=round(degrees(car.steer_limit), 8),
                    offsets_m=OFFSETS, controllers=CONTROLLERS, **asdict(setup))
    (output / "config.json").write_text(json.dumps(settings, indent=2) + "\n",
                                        encoding="utf-8", newline="\n")
    results, history = [], []
    for name in CONTROLLERS:
        for offset in OFFSETS:
            rows, status = simulate(name, offset, car, setup)
            results.append(summarize(name, rows, status, setup))
            history.extend(dict(controller=name, offset_m=offset, **asdict(r)) for r in rows)
    save_csv(output / "frames.csv", history)
    save_csv(output / "summary.csv", results)
    return results


if __name__ == "__main__":
    from plot_day2 import plot
    summaries = run()
    for case in summaries:
        print(case["controller"], case["offset_m"], case["status"],
              "PASS" if case["passed"] else "FAIL")
    plot(OUTPUT)
    if not all(case["passed"] for case in summaries):
        raise SystemExit("Straight-line checks failed. Inspect results/day2/summary.csv")
