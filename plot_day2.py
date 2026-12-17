"""Draw the straight-line experiment from its exported CSVs."""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import MultipleLocator


def read(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def plot(folder):
    settings = json.loads((folder / "config.json").read_text(encoding="utf-8"))
    data = read(folder / "frames.csv")
    summary = read(folder / "summary.csv")
    ink, muted = "#17324b", "#425c73"
    pp, st = "#00766f", "#b84c1a"
    fig = plt.figure(figsize=(11.6, 8.3), facecolor="white")
    layout = fig.add_gridspec(2, 2, height_ratios=[1.16, 1],
                              left=.095, right=.965, bottom=.10, top=.82, hspace=.56, wspace=.28)
    path = fig.add_subplot(layout[0, :])
    error, steering = fig.add_subplot(layout[1, 0]), fig.add_subplot(layout[1, 1])
    fig.text(.048, .941, "How the rear axle returns to a straight line",
             fontsize=20, weight="bold", color=ink)
    fig.text(.05, .894, f"Day 2    /    {settings['speed_m_s']:g} m/s constant speed"
             f"    /    {settings['wheelbase_m']:g} m wheelbase"
             f"    /    {settings['dt_s']:g} s time step"
             f"    /    ±{settings['max_steer_deg']:g}° steering limit", fontsize=11, color=muted)
    band = settings["band_m"] * 100
    for ax in (path, error, steering):
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["bottom", "left"]].set_color("#b4c2ce")
        ax.tick_params(axis="both", colors=muted, labelsize=9.5, length=3, pad=5)
        ax.set_axisbelow(True)
        ax.grid(color="#e1e8ee", lw=.75)
        ax.axhline(0, color="#7e91a1", lw=1.1)
        ax.xaxis.label.set_color(ink)
        ax.yaxis.label.set_color(ink)
    error.axhspan(-band, band, color="#e0eaf3", zorder=-2)
    for sign in (-1, 1):
        error.axhline(sign * band, color="#879eb0", lw=.8, ls=":")
    handles = []
    for key, title, color, style in (("pure_pursuit", "Pure Pursuit", pp, "-"),
                                     ("stanley", "Stanley", st, (0, (4, 2)))):
        for offset in settings["offsets_m"]:
            run = [r for r in data if r["controller"] == key and float(r["offset_m"]) == offset]
            x, y, t = ([float(r[k]) for r in run] for k in ("rear_x_m", "rear_y_m", "time_s"))
            line, = path.plot(x, y, color=color, ls=style, lw=2.2 if offset else 1.15,
                              alpha=1 if offset else .6, label=title)
            if offset != 1.0:
                continue
            handles.append(line)
            error.plot(t, [v * 100 for v in y], color=color, ls=style, lw=2.2)
            # Each angle applies up to the next timestamp, including the last partial step.
            applied = [float(row["applied_deg"]) for row in run[:-1]]
            steering.stairs(applied, t, baseline=None, lw=2.0, color=color, ls=style)
            stats = next(r for r in summary if r["controller"] == key and float(r["offset_m"]) == offset)
            if stats["first_entry_s"] and stats["first_entry_s"] != stats["settled_s"]:
                entry = float(stats["first_entry_s"])
                value = y[t.index(entry)] * 100
                error.scatter(entry, value, s=40, color="white", edgecolor=color, zorder=4)
                error.annotate(f"{entry:g} s   first entry", (entry, value), xytext=(22, 32),
                               textcoords="offset points", color=color, fontsize=9,
                               arrowprops={"arrowstyle": "-", "color": color, "shrinkB": 4})
            if stats["settled_s"]:
                when = float(stats["settled_s"])
                index = t.index(when)
                val = y[index] * 100
                error.scatter(when, val, s=48, color=color, edgecolor="white", zorder=4)
                error.annotate(f"{when:g} s", (when, val), xytext=(9, 12 if val > 0 else -21),
                               textcoords="offset points", color=color, fontsize=10, weight="bold")
    path.legend(handles=handles, loc="lower right", bbox_to_anchor=(1.0, 1.02),
                borderaxespad=0, ncol=2, frameon=False, handlelength=3, fontsize=10.5)
    path.set_title("All six runs   /   Left, centred and right starts", loc="left",
                   fontsize=12.5, weight="bold", color=ink, pad=11)
    path.set(xlim=(0, settings["length_m"]), ylim=(-1.12, 1.12),
             xlabel="Distance along the road (m)", ylabel="Rear offset (m)")
    path.xaxis.set_major_locator(MultipleLocator(3))
    path.yaxis.set_major_locator(MultipleLocator(.5))
    path.text(.984, .64, "Centred starts stay on the line", ha="right", va="center",
              color=muted, transform=path.transAxes, fontsize=10)
    error.set_title(f"Left start   /   Staying within ±{band:g} cm", loc="left",
                    fontsize=11.6, weight="bold", color=ink, pad=11)
    error.set(xlim=(1.3, 10), ylim=(-10.8, 16), xlabel="Time (s)", ylabel="Rear offset (cm)")
    error.yaxis.set_major_locator(MultipleLocator(5))
    error.xaxis.set_major_locator(MultipleLocator(1))
    steering.set_title("Left start   /   First four seconds", loc="left",
                       fontsize=11.6, weight="bold", color=ink, pad=11)
    steering.set(xlim=(0, 4), ylim=(-34, 21), xlabel="Time (s)", ylabel="Applied steering (°)")
    steering.xaxis.set_major_locator(MultipleLocator(.5))
    fig.savefig(folder / "straight.png", dpi=155, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    plot(Path(__file__).resolve().parent / "results" / "day2")
