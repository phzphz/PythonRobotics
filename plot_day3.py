"""Road geometry and the measured steering reversal, from the saved CSVs."""
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
import numpy as np


def read(path):
    with path.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def plot(folder):
    ink, muted, light = "#132d43", "#456077", "#dde7ed"
    pp, st = "#00776e", "#ba511f"
    fig = plt.figure(figsize=(12, 7.8), facecolor="white")
    grid = fig.add_gridspec(2, 6, left=.075, right=.965, top=.783, bottom=.142,
                            hspace=1.02, wspace=.95, height_ratios=(1, 1.2))
    fig.text(.04, .926, "Path tracking on three roads", color=ink, weight="bold", size=20)
    fig.text(.04, .877, "Reference paths in metres     /     The dot marks the start and the cross marks the finish.",
             color=muted, size=11)
    info = {s["road"]: s for s in read(folder / "geometry.csv")}
    for i, (name, label) in enumerate((("arc", "Circular arc"), ("s_bend", "S-bend"),
                                       ("lane_changes", "Lane changes"))):
        ax = fig.add_subplot(grid[0, 2*i:2*i+2])
        data = read(folder / "roads" / (name + ".csv"))
        x, y = [np.array([float(p[k]) for p in data]) for k in ("x_m", "y_m")]
        ax.plot(x, y, color=ink, lw=2.3)
        ax.scatter(x[0], y[0], s=42, color=pp, zorder=4)
        ax.scatter(x[-1], y[-1], s=58, color=st, marker="x", lw=2, zorder=4)
        ax.set_aspect("equal", adjustable="datalim")
        ax.margins(x=.075, y=.09)
        if name == "arc":
            ax.set_xticks([0, 10, 20, 30])
            ax.set_yticks([0, 10, 20, 30])
        else:
            ax.xaxis.set_major_locator(MaxNLocator(nbins=5, integer=True))
            ax.set_yticks([0, 10, 20] if name == "s_bend" else [-10, 0, 10])
        ax.set_title(label, loc="left", color=ink, weight="bold", pad=11, size=12)
        ax.text(0, -.31, f"{float(info[name]['length_m']):.1f} m long    /    "
                f"Min. radius {float(info[name]['min_radius_m']):.2f} m",
                transform=ax.transAxes, color=muted, size=9.5)
    axes = [fig.add_subplot(grid[1, :3]), fig.add_subplot(grid[1, 3:])]
    for name, title, color, ls in (("pure_pursuit", "Pure Pursuit", pp, "-"),
                                    ("stanley", "Stanley", st, "--")):
        data = read(folder / "frames" / f"s_bend_6mps_{name}.csv")
        s = [float(p["progress_m"]) for p in data]
        delta = [float(p["applied_deg"]) for p in data[:-1]]
        axes[0].stairs(delta, s, baseline=None, color=color, lw=1.8, ls=ls, label=title)
        axes[1].plot(s, [100 * float(p["signed_error_m"]) for p in data], color=color, ls=ls, lw=2.3)
    for ax, title, unit in zip(axes, ("Front-wheel steering", "Rear axle error"), ("Angle (°)", "Offset (cm)")):
        ax.set_title(title, loc="left", pad=10, size=12, weight="bold", color=ink)
        ax.axvline(36, ls=":", lw=1.4, color=muted)
        ax.axhline(0, lw=.9, color=muted, alpha=.6)
        ax.set(xlim=(24, 48), xticks=range(24, 49, 4), xlabel="Distance along path (m)", ylabel=unit)
    for ax in fig.axes:
        ax.tick_params(colors=muted, labelsize=9, length=0, pad=5)
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["bottom", "left"]].set_color("#bdccd6")
        ax.grid(color=light, lw=.7)
        ax.set_axisbelow(True)
        ax.xaxis.label.set_color(ink)
        ax.yaxis.label.set_color(ink)
    fig.text(.04, .451, "S-bend at 6 m/s", size=15, color=ink, weight="bold")
    fig.text(.243, .452, "The path changes curvature sign at 36 m.", size=10, color=muted)
    fig.legend(*axes[0].get_legend_handles_labels(), loc="center right",
               bbox_to_anchor=(.97, .46), ncol=2, frameon=False, fontsize=10.5)
    fig.text(.04, .03, "At 6.0 s both controllers first steer right after the left bend. "
             "Positive angles and offsets point left.", size=10, color=muted)
    fig.savefig(folder / "roads.png", dpi=155, facecolor="white",
                metadata={"Author": "Haozhe Peng (@phzphz)"})
    plt.close(fig)


if __name__ == "__main__":
    plot(Path(__file__).resolve().parent / "results" / "day3")
