# Path tracking with Pure Pursuit and Stanley

**Haozhe Peng** · [@phzphz](https://github.com/phzphz) · [Commit history](https://github.com/phzphz/PythonRobotics/commits/main/?author=phzphz) · [弯道实验](docs/plan.zh-CN.md) · [直线实验](docs/day2.zh-CN.md)

A Python simulation compares two steering controllers on the same kinematic bicycle model. In all six pairs of runs on bends, **Pure Pursuit had a lower root mean square error (RMSE) at the rear axle** and **Stanley had a lower mean absolute steering rate**. All 12 runs finished. The largest offset at the finish line was 4.55 cm.

## Tracking through bends

![Three reference paths and two plots of the S-bend at 6 m/s. Both controllers reverse steering near 36 m, but the rear axle errors differ.](results/day3/roads.png)

On the S-bend at 6 m/s, both controllers switched from left to right steering at the **6.0 s** sample. At that instant, the rear axle was 0.54 cm to the right of the path with Pure Pursuit and 7.61 cm to the right with Stanley. The 0.1 s control interval limits the timing comparison.

| S-bend | Rear axle RMSE at 3 m/s | Rear axle RMSE at 6 m/s | Mean absolute steering rate at 6 m/s |
|---|---:|---:|---:|
| Pure Pursuit | 0.75 cm | 1.82 cm | 3.55°/s |
| Stanley | 11.06 cm | 7.78 cm | 3.39°/s |

The size of the speed effect depends on how the model advances between commands. With forward Euler, Stanley’s RMSE fell by 3.28 cm on the faster S-bend run. Integrating the motion along a circular arc at the same control interval reduced that difference to 1.30 cm.

[All 12 runs](results/day3/summary.csv) · [Trajectories](results/day3/frames/) · [Road geometry](results/day3/geometry.csv) · [Controller selection](results/day3/practice.csv) · [Sensitivity checks](results/day3/sensitivity.csv)

## Recovery from a lateral offset

At 3 m/s, the car started one metre to the left of a straight path. With Pure Pursuit, it overshot the centreline by **6.56 cm** and settled within 5 cm of the line in **2.8 s**. With Stanley, it took **7.2 s** to settle and never crossed the line.

![Rear axle offset from a one-metre left start. Pure Pursuit crosses the centreline and settles at 2.8 seconds. Stanley approaches it without crossing and settles at 7.2 seconds.](docs/recovery.png)

[Six straight runs](results/day2/summary.csv) · [Steering and position data](results/day2/frames.csv) · [Full comparison](results/day2/straight.png) · [Model and controllers](tracking.py)

Pure Pursuit first entered the 5 cm band at 1.6 s. At that instant the car was still pointing 5.86° to the right. It left the band on the far side before returning. The settling time records the first sample after which the rear axle stayed inside the band for the rest of the run.

| One metre left of centre | Pure Pursuit | Stanley |
|---|---:|---:|
| Initial steering request | 47.63° right | 9.46° right |
| Applied steering | 30.00° right | 9.46° right |
| First entry into the band | 1.6 s | 7.2 s |
| Time to settle | 2.8 s | 7.2 s |

Both controllers produced mirror-image paths from the right and held a centred start without steering. All six runs met the finish and alignment criteria.

## Experimental design

The [original PythonRobotics examples](docs/day1.zh-CN.md) use different roads, target speeds and steering limits. In both runs, the simulation stopped when the controller selected the last waypoint. The rear axle was still 4.26 m from the endpoint for Pure Pursuit and 1.73 m away for Stanley.

Both studies use a 2.9 m wheelbase, a 0.1 s time step and a ±30° steering limit. Pure Pursuit aims at a point ahead of the rear axle. Stanley combines heading error with displacement at the front axle. Both runs in each pair use the rear axle to measure tracking error and detect the finish.

The [36 m straight](run_day2.py) uses a [fixed 2.3 m lookahead](results/day2/config.json) at 3 m/s. The [bend study](run_day3.py) uses a separate practice road to select one setting per controller across both speeds. The [locked settings](bend_study.json) give a lookahead of 1.3 m at 3 m/s and 1.6 m at 6 m/s, and a Stanley gain of 0.5 s⁻¹. Both selections fell at the lower end of their candidate ranges. The findings apply to these roads, speeds, settings and rear axle scoring rule.

## Reproducibility and sources

[Reproduction notes](docs/reproduction.md) · [Model tests](test_day2.py) · [Bend tests](test_day3.py) · [Original example trajectories](results/day1/overview.png)

[phzphz/PythonRobotics](https://github.com/phzphz/PythonRobotics) builds on [PythonRobotics by Atsushi Sakai and contributors](https://github.com/AtsushiSakai/PythonRobotics/tree/ef64608ceb0012f2a0b3d532fddc80243e807cfa) with a shared vehicle model, a common finish line and tests for both controllers. The [source manifest](third_party/source.json) lists the original examples and supporting modules distributed under the [upstream MIT licence](third_party/PythonRobotics/LICENSE).
