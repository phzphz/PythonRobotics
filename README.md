# Comparing Pure Pursuit and Stanley for vehicle path tracking

How do tracking accuracy and steering smoothness change as speed rises from 3 to 6 m/s on the same road?

**Day 2** checks whether both controllers can bring the same simulated vehicle back to a straight line. All six checks passed at 3 m/s. The paired benchmark on three curved roads is scheduled for Days 3 and 4.

[五天实验方案](docs/plan.zh-CN.md) · [第 1 天示例复跑](docs/day1.zh-CN.md) · [第 2 天直线纠偏与读图练习](docs/day2.zh-CN.md)

## Set up the environment

Run in PowerShell from the project root. The tested environment is CPython 3.13.1 on Windows x64. For a fresh checkout, create a local virtual environment and install the pinned dependencies once.

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pip check
```

## Day 2 · Straight-line recovery

Run the six cases and check the model and controllers from the project root.

```powershell
.\.venv\Scripts\python.exe .\run_day2.py
.\.venv\Scripts\python.exe -m unittest -v
```

Both controllers use [one rear-axle kinematic bicycle model](tracking.py) with a 2.9 m wheelbase, a 0.1 s step and a ±30° front-wheel steering limit. The rear axle starts 1 m left of the road, on the centreline or 1 m right, with zero heading error. Each run ends when the rear axle crosses the 36 m finish line or the 18 s time budget expires. A pass requires a crossing within 0.5 m of the centre, correct initial steering and a final two seconds within ±5 cm and ±1°. Centred runs must stay aligned throughout.

![Rear offsets for all six runs, with a close view of settling and applied steering for the left start](results/day2/straight.png)

With a 1 m offset, Pure Pursuit first entered the 5 cm band at 1.6 s, overshot the line by up to 6.56 cm and stayed in the band from 2.8 s. Stanley stayed on its starting side and entered the band at 7.2 s. Both held a centred start. These results describe one straight road at a single speed with the initial controller settings.

Inspect the [settings](results/day2/config.json), [per-step records](results/day2/frames.csv) and [six outcomes](results/day2/summary.csv). Positive lateral offset and steering point left. Each command applies from its timestamp until the next record. The last row of each run contains the state at termination. The [plotting script](plot_day2.py) reads the exported data.

## Day 1 · Original examples

Run both demos without opening GUI windows. Their roads, initial conditions and steering limits differ, so the two demos cannot establish which controller performs better.

```powershell
.\.venv\Scripts\python.exe .\run_day1.py
```

The runner checks the source files against [SHA-256 hashes](third_party/source.json), runs each original `main()` with animation disabled, and reads the simulation history on return. It checks that the final target was selected within the time limit and that all samples are finite. It replaces the six generated files in [results/day1](results/day1/) on each run.

| Demo | Target speed | Updates | Simulated time | Final selected index, zero-based |
|---|---:|---:|---:|---:|
| Pure Pursuit | 10 km/h | 404 | 40.4 s | 99 of 99 |
| Stanley | 30 km/h | 273 | 27.3 s | 2033 of 2033 |

![Example rear axle paths and speed histories](results/day1/overview.png)

The state CSVs include the initial sample. Coordinates are in metres, speed in m/s, time in seconds and yaw in radians. The route CSVs preserve the reference points. The [run summary](results/day1/summary.json) gives the final straight-line distance from the rear axle to the route endpoint. This distance cannot measure tracking accuracy along the route.

## Source and scope

The two demos, the spline and angle helpers and the [MIT license](third_party/PythonRobotics/LICENSE) are unchanged files from [Atsushi Sakai and contributors, PythonRobotics at ef64608](https://github.com/AtsushiSakai/PythonRobotics/tree/ef64608ceb0012f2a0b3d532fddc80243e807cfa). The Day 2 implementation uses the same steering principles with continuous targets on the line, a shared vehicle and a common stopping rule. This project also adds the experiments, tests, exported histories and plots.

This personal learning project lives at [phzphz/PythonRobotics](https://github.com/phzphz/PythonRobotics). Its GitHub account is `phzphz` and its project purpose is `personal-learning`.
