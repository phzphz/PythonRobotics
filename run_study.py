"""Reproduce the practice runs, 12 trials, sensitivity checks and paired comparisons."""
from curvature_study import run as run_curvature_study
from plot_day3 import plot
from plot_day4 import render
from plot_day5 import render as plot_curvature_study
from run_day3 import OUTPUT, run
from sensitivity import diagnostics


def main():
    runs = run()
    if len(runs) != 12 or any(row["status"] != "finished" for row in runs):
        raise SystemExit("Incomplete trials retained in results/day3/summary.csv")
    plot(OUTPUT)
    render(OUTPUT)
    checks = diagnostics()
    if len(checks) != 36 or any(row["status"] != "finished" for row in checks):
        raise SystemExit("Incomplete checks retained in results/day3/sensitivity.csv")
    adaptive, practice, comparisons = run_curvature_study()
    if (len(adaptive) != 6 or len(practice) != 22 or len(comparisons) != 6
            or any(row["status"] != "finished" for row in adaptive)):
        raise SystemExit("Incomplete adaptive trials retained in results/day5/")
    plot_curvature_study()
    print("12 baseline trials, 36 sensitivity checks and 6 curvature tests complete.")


if __name__ == "__main__":
    main()
