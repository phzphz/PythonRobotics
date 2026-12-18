"""One experiment with a shared rear-axle score and finish gate."""
from dataclasses import dataclass
from math import degrees, isfinite, radians, sqrt
from statistics import fmean

from roads import Road
from tracking import Bicycle, Pose, pure_pursuit, stanley, wrap


@dataclass(frozen=True)
class Frame:
    time_s: float
    rear_x_m: float
    rear_y_m: float
    yaw_deg: float
    speed_m_s: float
    progress_m: float
    projected_x_m: float
    projected_y_m: float
    signed_error_m: float
    heading_error_deg: float
    target_x_m: float | None = None
    target_y_m: float | None = None
    command_deg: float | None = None
    applied_deg: float | None = None


def vehicle(config):
    v = config["vehicle"]
    return Bicycle(v["wheelbase_m"], v["step_s"], radians(v["steer_limit_deg"]))


def steering(car, road, rear, nearest, speed, name, parameter, config):
    if name == "pure_pursuit":
        radius = parameter + speed * config["lookahead_gain_s"]
        target = road.preview(rear, nearest, radius)
        return pure_pursuit(car, rear, target), target
    if name == "stanley":
        front = road.project(car.front_axle(rear), extended=True)
        return stanley(car, rear, speed, front.point, front.yaw, parameter), front.point
    raise ValueError(f"Unknown controller {name}")


def simulate(road: Road, speed, name, parameter, config, *, model=None):
    """Log states before actuation and a final state without a fictitious steering sample."""
    limits = config["limits"]
    car = vehicle(config) if model is None else model
    if not isfinite(speed) or speed <= 0 or not isfinite(parameter) or parameter <= 0:
        raise ValueError("This experiment needs a positive speed and parameter")
    if not all(isfinite(x) and x > 0 for x in limits.values()):
        raise ValueError("Run limits must be positive and finite")
    deadline = road.length * limits["time_factor"] / speed
    rear = Pose(*map(float, road.xy[0]), float(road.yaw[0]))
    frames = []
    time = 0.0
    crossed = False
    while True:
        nearest = road.project((rear.x, rear.y))
        state = (time, rear.x, rear.y, degrees(rear.yaw), speed, nearest.s,
                 *nearest.point, nearest.error, degrees(wrap(nearest.yaw - rear.yaw)))
        if not all(map(isfinite, state)):
            status = "non_finite"
            break
        if crossed:
            lateral = abs(road.tangent[0] * (rear.y - road.xy[-1, 1])
                          - road.tangent[1] * (rear.x - road.xy[-1, 0]))
            status = "finished" if lateral <= limits["finish_tolerance_m"] else "missed_gate"
            break
        if abs(nearest.error) > limits["off_path_m"]:
            status = "off_path"
            break
        if time >= deadline - 1e-12:
            status = "timeout"
            break

        request, target = steering(car, road, rear, nearest, speed, name, parameter, config)
        if not all(map(isfinite, (request, *target))):
            status = "non_finite"
            break
        duration = min(car.dt, deadline - time)
        after, actual = car.step(rear, speed, request, duration=duration)
        # Only the exit straight can trigger the finish, even on a looping road.
        if nearest.s >= road.length - road.exit_m:
            before, end = road.gate_distance(rear), road.gate_distance(after)
            if before < 0 and end >= -1e-12 and end > before:
                # Linear interpolation is exact for Euler. Refine for curved motion.
                if model is None:
                    duration *= min(1.0, -before / (end - before))
                else:
                    lo, hi = 0.0, duration
                    for _ in range(40):
                        mid = (lo + hi) / 2
                        trial = car.step(rear, speed, request, duration=mid)[0]
                        if road.gate_distance(trial) < 0:
                            lo = mid
                        else:
                            hi = mid
                    duration = hi
                after, actual = car.step(rear, speed, request, duration=duration)
                crossed = True
        frames.append(Frame(*state, *target, degrees(request), degrees(actual)))
        rear = after
        time = time + duration if crossed else min(deadline, len(frames) * car.dt)
    frames.append(Frame(*state))
    return frames, status


def metrics(rows):
    """RMSE over sampled positions and mean absolute rate over steering timestamps."""
    errors = [r.signed_error_m for r in rows]
    commands = rows[:-1]
    travel = sum(abs(b.applied_deg - a.applied_deg) for a, b in zip(commands, commands[1:]))
    duration = commands[-1].time_s - commands[0].time_s if len(commands) > 1 else 0
    return {
        "rmse_m": sqrt(fmean(e * e for e in errors)),
        "mean_abs_rate_deg_s": travel / duration if duration else None,
        "max_abs_error_m": max(map(abs, errors)),
        "limited_steps": sum(abs(r.applied_deg - r.command_deg) > 1e-9 for r in commands),
    }
