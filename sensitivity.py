"""Diagnostics only. Keep the locked gains and isolate integration from sampling."""
from math import cos, sin, tan

from bend_sim import metrics, simulate, vehicle
from roads import make_road
from run_day3 import OUTPUT, load_config, write_csv
from tracking import Bicycle, Pose, wrap


class ArcStep(Bicycle):
    """Exact bicycle motion for constant steering and speed over a control interval."""

    def step(self, rear, speed, command, *, duration=None):
        _, steer = super().step(rear, speed, command, duration=duration)
        length = speed * (self.dt if duration is None else duration)
        turn = length * tan(steer) / self.wheelbase
        half = turn / 2
        chord = length * (sin(half) / half if half else 1.0)
        return Pose(rear.x + chord * cos(rear.yaw + half),
                    rear.y + chord * sin(rear.yaw + half),
                    wrap(rear.yaw + turn)), steer


def diagnostics(output=OUTPUT):
    cfg = load_config()
    base = vehicle(cfg)
    results = []
    for method, dt in (("euler", .05), ("euler", .025), ("arc", base.dt)):
        model = (ArcStep(base.wheelbase, dt, base.steer_limit) if method == "arc" else None)
        cfg["vehicle"]["step_s"] = dt
        for key in cfg["roads"]:
            road = make_road(key, **cfg["sampling"])
            for speed in cfg["speeds_m_s"]:
                for name, param in cfg["locked_parameters"].items():
                    frames, status = simulate(road, speed, name, param, cfg, model=model)
                    results.append(dict(method=method, step_s=dt, road=key, speed_m_s=speed,
                                        controller=name, status=status, **metrics(frames)))
    output.mkdir(parents=True, exist_ok=True)
    write_csv(output / "sensitivity.csv", results)
    return results


if __name__ == "__main__":
    results = diagnostics()
    completed = sum(r["status"] == "finished" for r in results)
    print(completed, "of", len(results), "checks finished")
    if completed != len(results):
        raise SystemExit("Incomplete checks retained in results/day3/sensitivity.csv")
