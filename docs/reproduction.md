# Reproducing the simulations

[Haozhe Peng · @phzphz](https://github.com/phzphz) · [Project overview](../README.md) · [Bends](../results/day3/summary.csv) · [Straight road](../results/day2/summary.csv)

The reference environment is Windows 11 x64 with CPython 3.13.1, NumPy 2.3.4, SciPy 1.17.1 and Matplotlib 3.10.7. The [dependency list](../requirements.txt) includes the versions used for the published figures. All paths below are relative to the repository root.

## Environment

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m pip check
```

## Bend experiments

The [study runner](../run_study.py) reproduces calibration, all 12 baseline trials, the three road plots, the comparison tables, 36 integration checks and six curvature-adaptive trials in one command. It regenerates the published files in [results/day3](../results/day3/), [results/day4](../results/day4/) and [results/day5](../results/day5/).

```powershell
.\.venv\Scripts\python.exe .\run_study.py
```

The [analysis](../compare_bends.py) pairs completed runs by road and speed. It checks the locked settings, timestamps, starting pose and finish progress, then recalculates the error and steering metrics from the frame records. Duplicate, missing or incomplete runs stop the comparison.

| Comparison output | Measurement |
|---|---|
| [pairs.csv](../results/day4/pairs.csv) and [overview.png](../results/day4/overview.png) | Six pairs of full runs. The CSV also records each signed offset of greatest magnitude and its position along the path. |
| [speed_effects.csv](../results/day4/speed_effects.csv) | Values at 3 and 6 m/s and the difference, calculated as high speed minus low speed. Steering change per metre divides the mean absolute rate by speed. |
| [Circular arc](../results/day4/arc.png), [S-bend](../results/day4/s_bend.png) and [lane changes](../results/day4/lane_changes.png) | Rear axle trajectories over the reference path, signed errors and held steering angles. Dots mark each run’s peak absolute error. |
| [arc_axles.csv](../results/day4/arc_axles.csv) and [axle offsets](../results/day4/arc_axles.png) | Mean signed error and RMSE in the middle third of the circular turn. The front point lies one wheelbase ahead of the rear axle along the recorded heading. Both axles use samples selected by rear axle progress. |

[plot_day4.py](../plot_day4.py) rebuilds the comparison tables and figures from the saved trials. The [comparison tests](../test_day4.py) check pairing, the distance denominator, the final partial interval and axle geometry.

```powershell
.\.venv\Scripts\python.exe .\plot_day4.py
.\.venv\Scripts\python.exe -m unittest -q
```

## Curvature-adaptive lookahead

The [curvature study](../curvature_study.py) keeps the original controller, bicycle, roads, time step and rear axle score. Its road adapter changes only the preview distance. The nominal distance is `L0 = 1 + 0.1*v` m. At rear axle progress `s`, linearly interpolate the road curvature `kappa(s)` and use `L(s) = max(Lmin, L0 / (1 + g*abs(kappa(s))))`, with `Lmin = max(0.7 m, 2*v*dt)`. The initial screening sweep uses a fixed 0.7 m minimum. The final sweep uses the speed-dependent minimum and the same practice-road score as the previous calibration, RMSE divided by 0.10 m plus mean absolute steering rate divided by 10°/s. Each gain must finish both 3 and 6 m/s practice runs. The lower score wins, with the smaller gain breaking ties. The script checks the selected 16 m gain against the locked configuration before evaluating held-out roads.

| Output | Contents |
|---|---|
| [pilot.csv](../results/day5/pilot.csv) | Eighteen runs from nine candidate gains, with a 0.7 m minimum lookahead. |
| [practice.csv](../results/day5/practice.csv) and [selected.json](../results/day5/selected.json) | Twenty-two runs from eleven gains and the selected gain. |
| [summary.csv](../results/day5/summary.csv) and [comparisons.csv](../results/day5/comparisons.csv) | Six adaptive trials and a paired recomputation from the saved baseline and adaptive frames. |
| [frames/](../results/day5/frames/) and [lookahead.csv](../results/day5/lookahead.csv) | Rear axle positions, steering and the distance requested by the adaptive rule at each control update. |
| [overview.png](../results/day5/overview.png), [calibration.png](../results/day5/calibration.png) and [lane changes](../results/day5/lane_changes_6mps.png) | Accuracy, steering rate, both practice sweeps and the detailed 6 m/s lane-change trial. |

[plot_day5.py](../plot_day5.py) regenerates the figures from saved baseline and adaptive frames. The [day-five tests](../test_day5.py) check that zero gain reproduces the baseline exactly, curvature sign does not change the preview distance, the speed-dependent floor and both practice and held-out runs.

The report includes a pilot at the original distance floor. It documents the large increase in 6 m/s arc steering rate and motivates the final two-control-interval floor. This protocol change and both sets of practice scores remain in the CSVs.

### Simulation and sensitivity checks

[run_day3.py](../run_day3.py) generates the roads and evaluates five candidates per controller at two speeds on a separate practice road. The score adds rear axle RMSE divided by 0.10 m to mean absolute steering rate divided by 10°/s. The two speeds carry equal weight. A candidate must finish both runs. The lowest average score wins, with the smaller value breaking ties. The runner checks both winners against the [locked parameters](../bend_study.json) before running the 12 formal trials.

Each pair starts on the centreline at the path heading. The simulation uses forward Euler at 0.1 s and ends when the rear axle crosses the finish line on the exit straight within 0.5 m of the centre. The time limit is 1.5 times the path length divided by speed. The maximum path deviation is 2 m. The summary retains failed trials and the runner exits with an error if any trial fails.

| Output in [results/day3](../results/day3/) | Contents |
|---|---|
| [roads/](../results/day3/roads/) and [geometry.csv](../results/day3/geometry.csv) | Coordinates, tangent angles, curvature, point spacing and radii for four roads |
| [practice.csv](../results/day3/practice.csv) and [selected.json](../results/day3/selected.json) | Twenty practice runs, their scores and the selected base lookahead in metres and gain in s⁻¹ |
| [frames/](../results/day3/frames/) | One CSV per run, named by road, speed and controller |
| [summary.csv](../results/day3/summary.csv) | Status, elapsed time, finish error, RMSE, mean absolute steering rate, peak error and steering saturation count |
| [roads.png](../results/day3/roads.png) | Road geometry and the steering reversal on the S-bend at 6 m/s, drawn by [plot_day3.py](../plot_day3.py) |
| [sensitivity.csv](../results/day3/sensitivity.csv) | Thirty-six additional runs generated by [sensitivity.py](../sensitivity.py) |

Distances in the CSVs use metres, angles use degrees and time uses seconds. Positive offsets and steering point left. The signed error uses the closest point on the finite polyline. A 10 m extension lets both controllers select targets beyond the finish. Pure Pursuit uses the forward intersection with its lookahead circle. Stanley projects the front axle onto the road.

RMSE gives each rear axle position equal weight, including the initial and final samples. Mean absolute steering rate divides the sum of absolute changes in applied steering by the time between the first and last steering samples. The final state has no steering command. A shortened last interval ends at the finish line.

The diagnostics reuse the locked parameters. The two Euler checks change the control interval and integration step together to 0.05 and 0.025 s. The third check keeps the 0.1 s interval and integrates constant speed and steering exactly along an arc. The [tests](../test_day3.py) cover projection, target geometry, calibration, finish conditions, failure handling and a quarter circle with a known endpoint.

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

The [example outputs](../results/day1/) include two reference paths, two state histories, a [summary](../results/day1/summary.json) and a [figure](../results/day1/overview.png). Positions are in metres and headings in radians. Each state history includes its initial sample. Each runner replaces its own generated outputs.

### Interactive versions

```powershell
.\.venv\Scripts\python.exe .\third_party\PythonRobotics\PathTracking\pure_pursuit\pure_pursuit.py
.\.venv\Scripts\python.exe .\third_party\PythonRobotics\PathTracking\stanley_control\stanley_control.py
```

The original scripts use an interactive Matplotlib backend. Their source and [MIT licence](../third_party/PythonRobotics/LICENSE) come from [PythonRobotics at ef64608](https://github.com/AtsushiSakai/PythonRobotics/tree/ef64608ceb0012f2a0b3d532fddc80243e807cfa).
