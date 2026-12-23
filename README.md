# Path tracking with Pure Pursuit and Stanley

**Haozhe Peng** · [@phzphz](https://github.com/phzphz) · [Commit history](https://github.com/phzphz/PythonRobotics/commits/main/?author=phzphz) · [弯道实验](docs/plan.zh-CN.md) · [直线实验](docs/day2.zh-CN.md)

A Python simulation compares two steering controllers on the same kinematic bicycle model. In all six pairs of runs on bends, **Pure Pursuit had a lower root mean square error (RMSE) at the rear axle** and **Stanley had a lower mean absolute steering rate**. All 12 runs finished. The largest offset at the finish line was 4.55 cm.

![Rear axle error, steering rate and steering change per metre for both controllers on all three roads at 3 and 6 m/s.](results/day4/overview.png)

[Paired results](results/day4/pairs.csv) · [Speed effects](results/day4/speed_effects.csv) · [All 12 runs](results/day3/summary.csv) · [Raw trajectories](results/day3/frames/) · [Reproduction notes](docs/reproduction.md)

## What changes at twice the speed?

On successive lane changes, the mean absolute steering rate rose from **5.30 to 11.15°/s** for Pure Pursuit and from **3.37 to 6.93°/s** for Stanley. The car also covered twice as much ground per second. Per metre travelled, steering change increased by just **5.28%** and **2.72%**, respectively.

| Road | Pure Pursuit rear RMSE at 3 → 6 m/s | Stanley rear RMSE at 3 → 6 m/s |
|---|---:|---:|
| [Circular arc](results/day4/arc.png) | 0.87 → 2.10 cm | 12.43 → 7.03 cm |
| [S-bend](results/day4/s_bend.png) | 0.75 → 1.82 cm | 11.06 → 7.78 cm |
| [Lane changes](results/day4/lane_changes.png) | 0.86 → 2.06 cm | 10.84 → 8.73 cm |

The three plots overlay the reference path and rear axle trajectories at their true scale. Signed offsets and applied front wheel angles share a distance axis below each map. On the [S-bend at 6 m/s](results/day3/roads.png), both controllers first steered right at the 6.0 s sample. Their rear axles were already 0.54 cm and 7.61 cm to the right of the path, respectively.

The measured speed effect depends on how the model advances between commands. With forward Euler, Stanley’s S-bend RMSE fell by 3.28 cm at the higher speed. [Integrating the motion along a circular arc](results/day3/sensitivity.csv) at the same 0.1 s control interval reduced that difference to 1.30 cm.

## Where tracking error is measured

The front and rear axles follow different radii through a turn. Pure Pursuit selects a target from the rear axle. Stanley uses the front axle to measure displacement. In the middle third of the 90° turn at 3 m/s, Pure Pursuit had the smaller **rear** axle RMSE (1.30 vs 19.92 cm). Stanley had the smaller **front** axle RMSE (5.43 vs 26.21 cm).

![Mean signed offsets on the central third of the circular arc. The rear axle is closer to the reference for Pure Pursuit, and the front axle is closer for Stanley.](results/day4/arc_axles.png)

The [axle comparison](results/day4/arc_axles.csv) uses the same timestamps for both axles within each run. The chart shows the direction of the mean offset. All six full runs per controller use rear axle RMSE for scoring.

## Curvature-adaptive lookahead

The [extra experiment](day5_study.json) changes Pure Pursuit's preview distance in response to local path curvature. The fixed baseline uses `L0 = 1.0 + 0.1*v` metres. The adaptive distance is `L = max(Lmin, L0 / (1 + g*abs(kappa)))`, where `kappa` is linearly interpolated at the rear axle's projected path position and the selected gain is `g = 16 m`. The lower bound is `Lmin = max(0.7 m, 2*v*dt)`, or 0.7 m at 3 m/s and 1.2 m at 6 m/s. The controller, roads, bicycle model, 0.1 s update rate and rear axle scoring stay the same. A gain of zero reproduces the baseline exactly.

An initial sweep with a fixed 0.7 m floor chose the largest trial gain and increased steering rate by about 250% on the 6 m/s arc. The final sweep uses a minimum of two control intervals of travel. It selected 16 m on the separate practice road using both speeds and the established score, RMSE divided by 0.10 m plus steering rate divided by 10°/s. The [pilot](results/day5/pilot.csv) and [final practice runs](results/day5/practice.csv) record both sweeps.

Pure Pursuit steers toward a point ahead of the rear axle. A fixed lookahead leaves the target distance unchanged as the road curvature changes. The adaptive rule moves that target closer in the turns. This reduces rear axle error in these six tests, while four tests also show a higher steering rate. The 6 m/s lane-change plot shows both the tighter path match and quicker angle changes.

| Road | Speed | Fixed RMSE | Adaptive RMSE | Steering-rate change |
|---|---:|---:|---:|---:|
| Arc | 3 m/s | 0.87 cm | 0.46 cm | +39.6% |
| Arc | 6 m/s | 2.10 cm | 1.58 cm | +12.3% |
| S-bend | 3 m/s | 0.75 cm | 0.41 cm | −0.5% |
| S-bend | 6 m/s | 1.82 cm | 1.36 cm | −1.0% |
| Lane changes | 3 m/s | 0.86 cm | 0.45 cm | +4.4% |
| Lane changes | 6 m/s | 2.06 cm | 1.54 cm | +9.0% |

![Root mean square rear axle error and mean absolute steering rate across all six baseline, adaptive and Stanley runs.](results/day5/overview.png)

The adaptive controller reduced rear axle RMSE in all six held-out tests, by **24.9–47.8%**. Its steering rate decreased slightly on the S-bend and increased on the other four tests. On the 3 m/s arc, the relative increase looks large because the baseline rate is small, rising by 0.59°/s from 1.48 to 2.07°/s. These results show an accuracy-versus-steering-activity trade-off in this noise-free bicycle model. They do not establish performance with tyre slip, actuator delay or measured vehicle data.

The plots of [gain calibration](results/day5/calibration.png) and [6 m/s lane changes](results/day5/lane_changes_6mps.png) show how the setting changes and what it does to the path error, wheel angle and lookahead distance.

[Six comparisons](results/day5/comparisons.csv) · [Every adaptive pose](results/day5/frames/) · [Lookahead traces](results/day5/lookahead.csv) · [Reproduction method](docs/reproduction.md#curvature-adaptive-lookahead)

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

The [36 m straight](run_day2.py) uses a [fixed 2.3 m lookahead](results/day2/config.json) at 3 m/s. The [bend study](run_day3.py) uses a [separate practice road](results/day3/practice.csv) to select one setting per controller across both speeds. The [locked settings](bend_study.json) give a lookahead of 1.3 m at 3 m/s and 1.6 m at 6 m/s, and a Stanley gain of 0.5 s⁻¹. Both selections fell at the lower end of their candidate ranges. The findings apply to these roads, speeds, settings and rear axle scoring rule.

## Reproducibility and sources

[Study runner](run_study.py) · [Comparison code](compare_bends.py) · [Project handoff](docs/project-handoff.zh-CN.md) · [CV project description](docs/cv-project-description.en.md) · [Model tests](test_day2.py) · [Bend tests](test_day3.py) · [Comparison tests](test_day4.py) · [Curvature experiment](curvature_study.py) · [Curvature tests](test_day5.py) · [Original example trajectories](results/day1/overview.png)

[phzphz/PythonRobotics](https://github.com/phzphz/PythonRobotics) builds on [PythonRobotics by Atsushi Sakai and contributors](https://github.com/AtsushiSakai/PythonRobotics/tree/ef64608ceb0012f2a0b3d532fddc80243e807cfa) with a shared vehicle model, a common finish line and tests for both controllers. The [source manifest](third_party/source.json) lists the original examples and supporting modules distributed under the [upstream MIT licence](third_party/PythonRobotics/LICENSE).
