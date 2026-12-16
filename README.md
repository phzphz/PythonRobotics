# Comparing Pure Pursuit and Stanley for vehicle path tracking

How do tracking accuracy and steering smoothness change as speed rises from 3 to 6 m/s on the same road?

**Day 1** reproduces the two upstream examples. The paired benchmark on three roads is planned for Days 2–5. The examples use different roads, steering limits and initial conditions, so their results cannot establish which controller performs better.

[中文七天实验方案](docs/plan.zh-CN.md) · [第 1 天运行记录与读图练习](docs/day1.zh-CN.md)

## Reproduce Day 1

Run in PowerShell from the project root. The tested environment is CPython 3.13.1 on Windows x64. For a fresh checkout, create a local virtual environment and install the pinned dependencies once.

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pip check
```

Run both demos without opening GUI windows.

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

The two demos, the spline and angle helpers and the [MIT license](third_party/PythonRobotics/LICENSE) are unchanged files from [Atsushi Sakai and contributors, PythonRobotics at ef64608](https://github.com/AtsushiSakai/PythonRobotics/tree/ef64608ceb0012f2a0b3d532fddc80243e807cfa). This project adds a reproducible runner, checks, exported histories, plots and the experimental design.

This personal learning project lives at [phzphz/PythonRobotics](https://github.com/phzphz/PythonRobotics). Its GitHub account is `phzphz` and its project purpose is `personal-learning`.
