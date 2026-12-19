"""Reproduce the practice runs, 12 trials, sensitivity checks and paired comparisons."""
from plot_day3 import plot
from plot_day4 import render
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
    print("12 trials, 6 pairs and 36 sensitivity checks complete.")


if __name__ == "__main__":
    main()
