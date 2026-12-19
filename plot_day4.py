"""Static figures for the bend comparison, generated from the formal trajectories."""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator
import numpy as np

from compare_bends import DESTINATION, analyse
from run_day3 import CONTROLLERS, load_config

INK, MUTED, GRID = "#142e44", "#4a6377", "#dbe5eb"
TEAL, RUST = "#00756d", "#b54c1b"
FILL = "#f0f5f8"
NAMES = {"pure_pursuit": "Pure Pursuit", "stanley": "Stanley"}
ROADS = {"arc": "Circular arc", "s_bend": "S-bend", "lane_changes": "Lane changes"}
COLOURS = {"pure_pursuit": TEAL, "stanley": RUST}


def save(fig, path):
    fig.savefig(path, dpi=160, facecolor="white", metadata={"Author": "Haozhe Peng (@phzphz)"})
    plt.close(fig)


def heading(fig, title, subtitle):
    fig.text(.04, .924, title, size=21, weight="bold", color=INK)
    fig.text(.04, .862, subtitle, size=11.3, color=MUTED)


def clean(ax, grid="both"):
    ax.set_axisbelow(True)
    ax.grid(axis=grid, color=GRID, lw=.75)
    ax.spines[:].set_visible(False)
    ax.tick_params(length=0, labelsize=9.5, pad=6, colors=MUTED)
    ax.xaxis.label.set_color(MUTED)
    ax.yaxis.label.set_color(MUTED)


def bar_key(fig, y):
    handles = [Line2D([], [], color=COLOURS[k], lw=7, solid_capstyle="butt", label=NAMES[k])
               for k in CONTROLLERS]
    fig.legend(handles=handles, loc="center right", bbox_to_anchor=(.97, y),
               frameon=False, ncol=2, columnspacing=1.5, handlelength=1.65,
               fontsize=11, labelcolor=INK)


def overview(pairs, path):
    fig = plt.figure(figsize=(13.3, 7.25))
    heading(fig, "Tracking error and steering rate",
            "Three roads at two speeds. Each bar covers a complete run, including both straight sections.")
    bar_key(fig, .935)
    grid = fig.add_gridspec(1, 3, left=.218, right=.975, top=.736, bottom=.123, wspace=.19)
    measures = [("rmse_m", "Rear axle RMSE", "cm", 100, 15, [0, 3, 6, 9, 12]),
                ("mean_abs_rate_deg_s", "Mean absolute steering rate", "°/s", 1, 13.6, [0, 3, 6, 9, 12]),
                ("change_deg_m", "Steering change per metre", "°/m", 1, 2.3, [0, .5, 1, 1.5, 2])]
    for i, (key, title, unit, scale, limit, ticks) in enumerate(measures):
        ax = fig.add_subplot(grid[0, i])
        clean(ax, "x")
        ax.set(xlim=(0, limit), ylim=(5.6, -.6), yticks=[], xticks=ticks)
        ax.set_title(f"{title} ({unit})", loc="left", pad=12, weight="bold", size=11, color=INK)
        for j, row in enumerate(pairs):
            if i == 0:
                axis = ax.get_yaxis_transform()
                if j % 2 == 0:
                    ax.text(-.84, j+.5, ROADS[row["road"]], transform=axis, va="center",
                            size=11.4, color=INK, weight="bold")
                ax.text(-.07, j, f"{row['speed_m_s']:g} m/s", ha="right", va="center",
                        transform=axis, size=10.5, color=MUTED)
            if j in (2, 3):
                ax.axhspan(j-.5, j+.5, color=FILL, zorder=-1)
            for controller, dy in zip(CONTROLLERS, (-.175, .175)):
                value = row[controller + "_" + key] * scale
                colour = COLOURS[controller]
                ax.barh(j+dy, value, height=.255, color=colour)
                ax.text(value + .024*limit, j+dy, f"{value:.2f}", va="center", color=colour,
                        size=10, weight="bold")
    fig.text(.04, .027, "Steering change per metre divides the mean absolute steering rate by the constant vehicle speed.",
             color=MUTED, size=10.4)
    save(fig, path)


def axles(rows, path):
    fig = plt.figure(figsize=(12.4, 5.9))
    heading(fig, "Which axle follows the arc?",
            "Mean signed offset over the middle third of the 90° left turn. Both axles use the same samples within each run.")
    bar_key(fig, .934)
    grid = fig.add_gridspec(1, 2, left=.12, right=.965, top=.71, bottom=.20, wspace=.14)
    speeds = sorted({r["speed_m_s"] for r in rows})
    for i, position in enumerate(("rear", "front")):
        ax = fig.add_subplot(grid[0, i])
        clean(ax, "x")
        ax.set(xlim=(-34, 30), ylim=(1.55, -.55), yticks=[], xticks=range(-30, 31, 10))
        ax.axvline(0, color=INK, lw=1.0)
        ax.axhline(.5, color=GRID, lw=1.0)
        ax.set_title(position.title() + " axle", loc="left", pad=13, weight="bold", size=13, color=INK)
        for j, speed in enumerate(speeds):
            if i == 0:
                ax.text(-.04, j, f"{speed:g} m/s", transform=ax.get_yaxis_transform(),
                        va="center", ha="right", size=12, color=INK, weight="bold")
            for k, dy in zip(CONTROLLERS, (-.16, .16)):
                row = next(r for r in rows if r["speed_m_s"] == speed and r["controller"] == k)
                x = row[position + "_mean_m"] * 100
                ax.barh(j+dy, x, height=.21, color=COLOURS[k])
                ax.text(x + np.sign(x)*.85, j+dy, f"{x:+.2f}", ha="left" if x>0 else "right",
                        color=COLOURS[k], va="center", weight="bold", size=10.5)
        ax.set_xlabel("Outside (−)                  Offset (cm)                  Inside (+)", labelpad=9)
    fig.text(.04, .034, f"Rear axle progress from {rows[0]['start_m']:.2f} m to {rows[0]['end_m']:.2f} m. "
             "The full route comparison uses rear axle RMSE.", color=MUTED, size=10.2)
    save(fig, path)

def road_figure(name, road, trials, cfg, path):
    """Map coordinates are unscaled. The lower traces share path progress in metres."""
    fig = plt.figure(figsize=(12.6, 9.4))
    heading(fig, ROADS[name], "Rear axle tracks at true scale. The lower plots show the same runs against distance along the path.")
    handles = [Line2D([], [], color="#afc2cf", lw=5, label="Reference path"),
               Line2D([], [], color=TEAL, lw=2.3, label="Pure Pursuit"),
               Line2D([], [], color=RUST, lw=2.3, ls="--", label="Stanley")]
    fig.legend(handles=handles, loc="center right", bbox_to_anchor=(.97, .936),
               frameon=False, ncol=3, fontsize=11, labelcolor=INK)
    grid = fig.add_gridspec(3, 2, left=.082, right=.97, top=.773, bottom=.102,
                            hspace=.53, wspace=.20, height_ratios=(1.08, 1, 1))
    begin, end = cfg["sampling"]["entry"], road.length - road.exit_m
    for i, v in enumerate(cfg["speeds_m_s"]):
        track, error, steering = [fig.add_subplot(grid[j, i]) for j in range(3)]
        for ax in (track, error, steering):
            clean(ax)
        track.set_title(f"{v:g} m/s", loc="left", color=INK, weight="bold", size=14, pad=9)
        track.set_title("Rear axle trajectory", loc="right", color=MUTED, size=10, pad=9)
        track.plot(*road.xy.T, color="#afc2cf", lw=5, solid_capstyle="round")
        track.set_aspect("equal", adjustable="datalim")
        track.margins(x=.055, y=.1)
        track.xaxis.set_major_locator(MaxNLocator(nbins=6, integer=True))
        track.yaxis.set_major_locator(MaxNLocator(nbins=4, integer=True))
        track.set(xlabel="x (m)", ylabel="y (m)")
        for ax in (error, steering):
            ax.axvspan(begin, end, color=FILL, zorder=-2)
            ax.axhline(0, color=MUTED, lw=.85)
            ax.set_xlim(0, road.length)
            ax.xaxis.set_major_locator(MaxNLocator(nbins=8, integer=True))
        error.set(ylabel="Rear offset (cm)", ylim=(-24, 24), yticks=range(-20, 21, 10))
        steering.set(xlabel="Distance along path (m)", ylabel="Steering (°)",
                     ylim=(-15, 15), yticks=range(-10, 11, 5))
        error.set_title("Signed tracking error", loc="left", color=INK, size=11, weight="bold", pad=8)
        steering.set_title("Applied front wheel angle", loc="left", color=INK, size=11, weight="bold", pad=8)
        for k in CONTROLLERS:
            trial = trials[name, v, k]
            style = dict(color=COLOURS[k], ls="-" if k == "pure_pursuit" else "--")
            track.plot(*trial.xy.T, **style, lw=1.7)
            error.plot(trial.progress, 100*trial.error, **style, lw=1.9)
            steering.stairs(trial.steer, trial.progress, baseline=None, **style, lw=1.65)
            peak = trial.peak
            error.scatter(trial.progress[peak], 100*trial.error[peak], s=40, color=COLOURS[k],
                          edgecolors="white", linewidth=.9, zorder=4)
    fig.text(.04, .024, "Shading marks the section between the entry and exit straights. "
             "Dots mark each run’s largest absolute offset. Positive values point left.",
             color=MUTED, size=10.1)
    save(fig, path)


def render(folder, destination=DESTINATION):
    roads, trials, pairs, axles_data = analyse(folder, destination)
    cfg = load_config()
    overview(pairs, destination / "overview.png")
    axles(axles_data, destination / "arc_axles.png")
    for name, road in roads.items():
        road_figure(name, road, trials, cfg, destination / f"{name}.png")


if __name__ == "__main__":
    from run_day3 import OUTPUT

    render(OUTPUT)
