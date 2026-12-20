"""Plots comparing a curvature-adaptive Pure Pursuit with the locked baseline."""
import json
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np

from compare_bends import read_csv
from curvature_study import OUTPUT
from roads import make_road
from run_day3 import OUTPUT as BASELINE, load_config as load_base_config

INK, MUTED, GRID = "#142e44", "#4a6377", "#dbe5eb"
BASE_COLOR, ADAPT, STANLEY = "#00756d", "#6454a4", "#b54c1b"
COLOURS = {"baseline": BASE_COLOR, "adaptive": ADAPT, "stanley": STANLEY}
NAMES = {"baseline": "Fixed-lookahead Pure Pursuit",
         "adaptive": "Curvature-adaptive Pure Pursuit", "stanley": "Stanley"}
ROAD_NAMES = {"arc": "Arc", "s_bend": "S-bend", "lane_changes": "Lane changes"}


def clean(ax):
    ax.set_axisbelow(True)
    ax.grid(color=GRID, lw=.75)
    ax.spines[:].set_visible(False)
    ax.tick_params(length=0, colors=MUTED, labelsize=9, pad=6)
    ax.xaxis.label.set_color(MUTED)
    ax.yaxis.label.set_color(MUTED)


def save(fig, path):
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Author": "Haozhe Peng (@phzphz)"})
    plt.close(fig)


def read_summary():
    return read_csv(OUTPUT / "comparisons.csv")


def overview(rows, path):
    fig, axes = plt.subplots(1, 2, figsize=(13.2, 5.7),
                             gridspec_kw={"left": .092, "right": .98,
                                          "top": .76, "bottom": .19, "wspace": .20})
    fig.text(.04, .925, "Curvature adaptation lowers rear axle error",
             size=20, weight="bold", color=INK)
    fig.text(.04, .865, "Six paired road-speed tests. Lower error and lower steering rate are preferable.",
             size=11.2, color=MUTED)
    series = ("baseline", "adaptive", "stanley")
    handles = [Line2D([], [], color=COLOURS[k], lw=7, solid_capstyle="butt", label=NAMES[k])
               for k in series]
    fig.legend(handles=handles, loc="center", bbox_to_anchor=(.56, .805), frameon=False,
               ncol=3, columnspacing=1.4, handlelength=1.7, fontsize=9.4,
               labelcolor=INK)
    labels = [f"{ROAD_NAMES[r['road']]}\n{float(r['speed_m_s']):g} m/s" for r in rows]
    x = np.arange(len(rows))
    width = .235
    metrics = (
        ("Rear axle RMSE (cm)",
         {"baseline": "baseline_rmse_m", "adaptive": "adaptive_rmse_m",
          "stanley": "stanley_rmse_m"}, 100),
        ("Mean absolute steering rate (°/s)",
         {"baseline": "baseline_rate_deg_s", "adaptive": "adaptive_rate_deg_s",
          "stanley": "stanley_rate_deg_s"}, 1),
    )
    for ax, (ylabel, fields, scale) in zip(axes, metrics, strict=True):
        clean(ax)
        ax.set_ylabel(ylabel, size=10)
        ax.set_xticks(x, labels)
        ax.set_xlim(-.55, len(rows)-.45)
        for j, series_name in enumerate(series):
            values = np.array([float(r[fields[series_name]])*scale for r in rows])
            xbar = x + (j-1)*width
            bars = ax.bar(xbar, values, width=width, color=COLOURS[series_name], label=NAMES[series_name])
            ax.bar_label(bars, fmt="%.2f" if scale == 100 else "%.2f",
                         padding=2, fontsize=7.8, color=COLOURS[series_name])
        ax.xaxis.grid(False)
        ax.yaxis.set_major_locator(MaxNLocator(nbins=6))
    fig.text(.04, .045, "The adaptive gain (16 m) was selected using both speeds on a separate practice road.",
             color=MUTED, size=9.8)
    save(fig, path)


def calibration(pilot, final, selected, path):
    fig, ax = plt.subplots(figsize=(9.8, 5.4))
    fig.subplots_adjust(left=.115, right=.965, top=.77, bottom=.16)
    fig.text(.04, .925, "Selecting the curvature gain on a practice road",
             size=19, weight="bold", color=INK)
    fig.text(.04, .86, "The same two-speed score is used in both sweeps. Lower scores are preferable.",
             size=10.8, color=MUTED)
    clean(ax)
    p = sorted({float(r["curvature_gain_m"]): float(r["mean_loss"])
                for r in pilot if r["speed_m_s"] == "3.0"}.items())
    f = sorted({float(r["curvature_gain_m"]): float(r["mean_loss"])
                for r in final if r["speed_m_s"] == "3.0"}.items())
    ax.plot(*zip(*p), marker="o", color="#7a8a99", lw=1.9, ms=5, label="Pilot, 0.70 m floor")
    ax.plot(*zip(*f), marker="o", color=ADAPT, lw=2.2, ms=5.2,
            label="Final, at least two control intervals")
    chosen = next(v for k, v in f if k == selected)
    ax.scatter([selected], [chosen], s=115, marker="*", color="#d48b00",
               edgecolor="white", lw=.75, zorder=4)
    ax.annotate(f"Selected {selected:g} m", (selected, chosen), xytext=(8, 13),
                textcoords="offset points", color=INK, weight="bold", fontsize=9)
    ax.set(xlabel="Curvature gain (m)", ylabel="Mean practice score")
    ax.legend(frameon=False, labelcolor=INK, fontsize=9.3, loc="upper right")
    ax.xaxis.set_major_locator(MaxNLocator(integer=True, nbins=9))
    save(fig, path)


def focus(path):
    base = load_base_config()
    road = make_road("lane_changes", **base["sampling"])
    speed = 6.0
    root = OUTPUT / "frames"
    folder = BASELINE / "frames"
    original = read_csv(folder / "lane_changes_6mps_pure_pursuit.csv")
    adapted = read_csv(root / "lane_changes_6mps_curvature_pure_pursuit.csv")
    stanley = read_csv(folder / "lane_changes_6mps_stanley.csv")
    ahead = read_csv(OUTPUT / "lookahead.csv")
    ahead = [r for r in ahead if r["run_id"] == "lane_changes_6mps_curvature_pure_pursuit"]
    line_rows = {"baseline": original, "adaptive": adapted, "stanley": stanley}
    fig = plt.figure(figsize=(12.2, 8.1))
    fig.text(.04, .927, "Curvature adaptation on successive lane changes",
             size=19, weight="bold", color=INK)
    fig.text(.04, .872, "Rear axle tracking at 6 m/s. The selected 16 m gain shortens preview in the turns.",
             size=10.8, color=MUTED)
    grid = fig.add_gridspec(2, 2, left=.087, right=.972, top=.77, bottom=.12,
                            wspace=.22, hspace=.41, height_ratios=(1, 1.1))
    route, err, steer, look = [fig.add_subplot(grid[i, j]) for i, j in
                               ((0, 0), (0, 1), (1, 0), (1, 1))]
    for ax in (route, err, steer, look):
        clean(ax)
    route.plot(*road.xy.T, color="#b8c6cf", lw=4.4, label="Reference")
    route.set_aspect("equal", adjustable="datalim")
    route.margins(.07, .12)
    route.set(xlabel="x (m)", ylabel="y (m)")
    route.set_title("Rear axle paths", loc="left", color=INK, weight="bold", size=11.5)
    styles = {"baseline": "-", "adaptive": "-", "stanley": "--"}
    for name, rows in line_rows.items():
        xx, yy = [np.asarray([float(r[k]) for r in rows])
                  for k in ("rear_x_m", "rear_y_m")]
        route.plot(xx, yy, color=COLOURS[name], ls=styles[name], lw=1.65)
        s = np.asarray([float(r["progress_m"]) for r in rows])
        lateral = np.asarray([float(r["signed_error_m"])*100 for r in rows])
        applied = np.asarray([float(r["applied_deg"]) for r in rows[:-1]])
        err.plot(s, lateral, color=COLOURS[name], ls=styles[name], lw=1.8)
        steer.stairs(applied, s, baseline=None, color=COLOURS[name],
                     ls=styles[name], lw=1.6)
    err.axhline(0, color=MUTED, lw=.8)
    err.set(xlabel="Distance along path (m)", ylabel="Rear offset (cm)", ylim=(-22, 22))
    err.set_title("Signed path error", loc="left", color=INK, weight="bold", size=11.5)
    steer.axhline(0, color=MUTED, lw=.8)
    steer.set(xlabel="Distance along path (m)", ylabel="Front wheel angle (°)", ylim=(-15, 15))
    steer.set_title("Applied steering", loc="left", color=INK, weight="bold", size=11.5)
    adapted_l = np.asarray([float(r["adapted_m"]) for r in ahead])
    nominal = np.asarray([float(r["nominal_m"]) for r in ahead])
    progress = np.asarray([float(r["progress_m"]) for r in ahead])
    look.plot(progress, nominal, color=BASE_COLOR, lw=1.7, ls="--", label="Fixed baseline")
    look.plot(progress, adapted_l, color=ADAPT, lw=2, label="Adaptive")
    look.axhline(float(ahead[0]["minimum_m"]), color=GRID, lw=1, ls=":")
    look.set(xlabel="Distance along path (m)", ylabel="Lookahead (m)",
             ylim=(.55, max(nominal)*1.12))
    look.set_title("Preview distance", loc="left", color=INK, weight="bold", size=11.5)
    look.legend(frameon=False, fontsize=8.3, labelcolor=INK)
    handles = [Line2D([], [], color=COLOURS[k], ls=styles[k], lw=2, label=NAMES[k])
               for k in ("baseline", "adaptive", "stanley")]
    fig.legend(handles=handles, loc="center right", bbox_to_anchor=(.965, .82),
               frameon=False, ncol=3, fontsize=8.8, columnspacing=1.2, labelcolor=INK)
    fig.text(.04, .038, "All runs use the same road, speed, bicycle model and 0.1 s update interval. Positive offset points left.",
             color=MUTED, size=9.2)
    save(fig, path)


def render(output=OUTPUT):
    rows = read_summary()
    if len(rows) != 6 or any(r["adaptive_status"] != "finished" for r in rows):
        raise RuntimeError("Cannot plot an incomplete adaptive comparison")
    pilot, final = read_csv(output / "pilot.csv"), read_csv(output / "practice.csv")
    selected = float(json.loads((output / "selected.json").read_text(encoding="utf-8"))
                     ["curvature_gain_m"])
    overview(rows, output / "overview.png")
    calibration(pilot, final, selected, output / "calibration.png")
    focus(output / "lane_changes_6mps.png")


if __name__ == "__main__":
    render()
