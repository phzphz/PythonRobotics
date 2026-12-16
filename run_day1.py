"""Reproduce the two pinned PythonRobotics demos and save their own histories."""
import hashlib
import importlib
import json
import math
from pathlib import Path
import platform
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import scipy


ROOT = Path(__file__).resolve().parent
SOURCE = ROOT / "third_party" / "PythonRobotics"
OUTPUT = ROOT / "results" / "day1"


def check_source():
    manifest = json.loads((SOURCE.parent / "source.json").read_text(encoding="utf-8"))
    for name, expected in manifest["sha256"].items():
        if hashlib.sha256((SOURCE / name).read_bytes()).hexdigest() != expected:
            raise ValueError(f"Upstream file differs from the pinned version: {name}")
    return manifest["commit"]


def run_main(module):
    # Both upstream main() functions return None. Read their final local histories
    # at return, without copying the control loop or editing either source file.
    data = {}

    def capture(frame, event, arg):
        if event == "return" and frame.f_code is module.main.__code__:
            data.update(frame.f_locals)

    previous, animated = sys.getprofile(), module.show_animation
    try:
        module.show_animation = False
        sys.setprofile(capture)
        module.main()
    finally:
        sys.setprofile(previous)
        module.show_animation = animated
    return data


def collect(name):
    module = importlib.import_module(f"PathTracking.{name}.{name}")
    data = run_main(module)
    pp = name == "pure_pursuit"
    history = vars(data["states"]) if pp else data
    time, x, y, yaw, v = (np.asarray(history[k]) for k in ("t", "x", "y", "yaw", "v"))
    # In the forward Pure Pursuit demo, (x,y) is half a wheelbase ahead of the rear.
    offset = module.WB / 2 if pp else 0.0
    rx, ry = x - offset * np.cos(yaw), y - offset * np.sin(yaw)
    states = np.column_stack((time, x, y, yaw, v, rx, ry))
    route = np.column_stack((data["cx"], data["cy"]))
    if not (np.isfinite(states).all() and np.isfinite(route).all()):
        raise ValueError(f"{name}: non-finite states or route")
    if len(time) < 2 or time[0] != 0 or not np.allclose(np.diff(time), module.dt):
        raise ValueError(f"{name}: incomplete time history")
    idx = int(data["target_ind" if pp else "target_idx"])
    limit = data["T" if pp else "max_simulation_time"]
    if idx != len(route) - 1 or time[-1] > limit + 1e-9:
        raise RuntimeError(f"{name}: last target not selected within {limit} s")
    summary = {
        "steps": len(time) - 1, "simulation_s": round(float(time[-1]), 6),
        "dt_s": module.dt, "target_kmh": round(data["target_speed"] * 3.6, 6),
        "final_kmh": round(float(v[-1]) * 3.6, 6),
        "target_index": idx, "last_index": len(route) - 1,
        "rear_to_endpoint_m": round(math.dist((rx[-1], ry[-1]), route[-1]), 6),
    }
    return states, route, summary


def draw(runs):
    fig, axes = plt.subplots(2, 2, figsize=(12, 8), width_ratios=(1.4, 1))
    fig.subplots_adjust(left=.07, right=.97, bottom=.09, top=.83, wspace=.26, hspace=.54)
    navy, teal, orange = "#17334a", "#007f80", "#bd531e"
    fig.text(.07, .946, "Day 1   /   Two original driving examples",
             size=19, weight="bold", color=navy)
    fig.text(.07, .9, "Different roads, starts and speeds. Each row shows one independent run.",
             size=11, color=navy)
    for (ax, speed), (name, (states, route, info)) in zip(axes, runs.items()):
        t, x, y, yaw, v, rx, ry = states.T
        title = "Pure Pursuit" if name == "pure_pursuit" else "Stanley"
        ax.set_title(f"{title}   /   Rear axle path", loc="left", color=navy, weight="bold")
        ax.plot(rx, ry, color=teal, lw=2.4, label="Rear axle")
        ax.plot(*route.T, color=navy, lw=1.45, ls="--", label="Reference")
        ax.scatter(rx[0], ry[0], s=40, color=teal, ec="white", zorder=4, label="Start")
        ax.scatter(*route[-1], s=65, color=orange, marker="x", zorder=5, label="Road end")
        ax.scatter(rx[-1], ry[-1], s=40, facecolor="white", edgecolor=teal,
                   linewidth=1.8, zorder=6)
        ax.annotate(f"Final rear axle\n{info['rear_to_endpoint_m']:.2f} m from end",
                    xy=(rx[-1], ry[-1]), xytext=(14, 40) if name == "pure_pursuit" else (-138, -32),
                    textcoords="offset points", color=navy, fontsize=9,
                    arrowprops={"arrowstyle": "-", "shrinkB": 5, "color": teal})
        ax.set(xlabel="x (m)", ylabel="y (m)")
        ax.set_aspect("equal", adjustable="datalim")
        ax.margins(.075)
        target = info["target_kmh"]
        speed.set_title(f"Speed   /   Target {target:g} km/h", loc="left", color=navy, weight="bold")
        speed.plot(t, v * 3.6, color=teal, lw=2.5)
        speed.axhline(target, color=navy, lw=1.4, ls="--")
        speed.set(xlim=(0, t[-1]), ylim=(0, target * 1.18),
                  xlabel="Simulation time (s)", ylabel="Speed (km/h)")
        speed.text(.95, .13, f"{info['steps']} steps  /  {t[-1]:.1f} s",
                   ha="right", transform=speed.transAxes, color=navy, size=11)
        for panel in (ax, speed):
            panel.spines[["right", "top"]].set_visible(False)
            panel.spines[["bottom", "left"]].set_color("#aec2ca")
            panel.tick_params(colors=navy, labelsize=9)
            panel.set_axisbelow(True)
            panel.grid(color="#e2eaed", lw=.8)
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc="upper right",
               bbox_to_anchor=(.975, .972), ncol=2, frameon=False, fontsize=10)
    fig.savefig(OUTPUT / "overview.png", dpi=160)
    plt.close(fig)


def main():
    commit = check_source()
    sys.path.insert(0, str(SOURCE))
    runs = {name: collect(name) for name in ("pure_pursuit", "stanley_control")}
    OUTPUT.mkdir(parents=True, exist_ok=True)
    report = {"commit": commit, "python": platform.python_version(), "os": platform.system(),
              "numpy": np.__version__, "scipy": scipy.__version__,
              "matplotlib": matplotlib.__version__, "runs": {}}
    for name, (states, route, info) in runs.items():
        with (OUTPUT / f"{name}.csv").open("w", encoding="utf-8", newline="\n") as out:
            np.savetxt(out, states, delimiter=",", fmt="%.10f", comments="",
                       header="time_s,state_x_m,state_y_m,yaw_rad,speed_m_s,rear_x_m,rear_y_m")
        with (OUTPUT / f"{name}_route.csv").open("w", encoding="utf-8", newline="\n") as out:
            np.savetxt(out, route, delimiter=",", fmt="%.10f", header="x_m,y_m", comments="")
        report["runs"][name] = info
        print(f"{name}: {info['steps']} steps, {info['simulation_s']} s, "
              f"target {info['target_index']}/{info['last_index']}, "
              f"rear axle {info['rear_to_endpoint_m']:.3f} m from route end")
    draw(runs)
    (OUTPUT / "summary.json").write_text(
        json.dumps(report, indent=2) + "\n", encoding="utf-8", newline="\n"
    )


if __name__ == "__main__":
    main()
