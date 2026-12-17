# Reproducing the simulations

[Haozhe Peng · @phzphz](https://github.com/phzphz) · [Project overview](../README.md) · [Results](../results/day2/summary.csv)

The reference environment is Windows 11 x64 with CPython 3.13.1, NumPy 2.3.4, SciPy 1.17.1 and Matplotlib 3.10.7. The [dependency list](../requirements.txt) includes the versions used for the published figures. All paths below are relative to the repository root.

## Environment

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pip check
```

## Straight-line experiment

```powershell
.\.venv\Scripts\python.exe .\run_day2.py
.\.venv\Scripts\python.exe -m unittest -v
```

The [runner](../run_day2.py) evaluates both controllers at three initial offsets. The vehicle travels at 3 m/s with zero initial heading error. A run passes when the rear axle crosses the 36 m finish line within 18 s and within 0.5 m of the centre, with a lateral error of at most 5 cm and a heading error of at most 1° throughout the final two seconds. Offset starts also require a first turn towards the line. Centred starts must stay aligned without steering.

| Output | Contents |
|---|---|
| [config.json](../results/day2/config.json) | Vehicle geometry, timing, gains and thresholds |
| [frames.csv](../results/day2/frames.csv) | Rear axle position, heading, speed, target, requested angle and applied angle |
| [summary.csv](../results/day2/summary.csv) | Completion status, first entry, settling time, overshoot and steering saturation |
| [straight.png](../results/day2/straight.png) | All six trajectories, close-up of recovery and the first four seconds of steering |

Positive steering and lateral displacement point left. The straight-line CSV uses degrees for angles. Each command applies until the next timestamp. The final sample records only the vehicle state. The last interval can be shorter than 0.1 s when the rear axle crosses the finish line between updates.

[plot_day2.py](../plot_day2.py) recreates the figure from the saved configuration and CSVs. The [test suite](../test_day2.py) covers model geometry, steering limits, sign conventions, symmetry, settling and failure cases.

## Original PythonRobotics examples

```powershell
.\.venv\Scripts\python.exe .\run_day1.py
```

The [example runner](../run_day1.py) checks the [SHA-256 manifest](../third_party/source.json) and calls each original `main()` with animation disabled. It reads the local histories on return using `sys.setprofile`, so the extractor depends on the pinned upstream version. The checks cover finite values, time spacing and selection of the final target within 100 s.

The [example outputs](../results/day1/) include two reference paths, two state histories, a [summary](../results/day1/summary.json) and a [figure](../results/day1/overview.png). Positions are in metres and headings in radians. Each state history includes its initial sample. Both runners replace their own generated outputs on each run.

### Interactive versions

```powershell
.\.venv\Scripts\python.exe .\third_party\PythonRobotics\PathTracking\pure_pursuit\pure_pursuit.py
.\.venv\Scripts\python.exe .\third_party\PythonRobotics\PathTracking\stanley_control\stanley_control.py
```

The original scripts use an interactive Matplotlib backend. Their source and [MIT licence](../third_party/PythonRobotics/LICENSE) come from [PythonRobotics at ef64608](https://github.com/AtsushiSakai/PythonRobotics/tree/ef64608ceb0012f2a0b3d532fddc80243e807cfa).
