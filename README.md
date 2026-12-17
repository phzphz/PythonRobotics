# Path tracking with Pure Pursuit and Stanley

**Haozhe Peng** · [@phzphz](https://github.com/phzphz) · [Commit history](https://github.com/phzphz/PythonRobotics/commits/main/?author=phzphz) · [中文实验报告](docs/day2.zh-CN.md)

In a Python simulation at 3 m/s, the car started one metre to the left of a straight path. With Pure Pursuit, it overshot the centreline by **6.56 cm** and settled within 5 cm of the line in **2.8 s**. With Stanley, it took **7.2 s** to settle and never crossed the line.

![Rear axle offset from a one-metre left start. Pure Pursuit crosses the centreline and settles at 2.8 seconds. Stanley approaches it without crossing and settles at 7.2 seconds.](docs/recovery.png)

[Six runs](results/day2/summary.csv) · [Steering and position data](results/day2/frames.csv) · [Full comparison](results/day2/straight.png) · [Model and controllers](tracking.py)

## Recovery from a lateral offset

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

In the [shared experiment](run_day2.py), both controllers drive the same kinematic bicycle model along a 36 m straight road. The wheelbase is 2.9 m, the time step is 0.1 s and steering is limited to ±30°. Pure Pursuit aims at a point 2.3 m from the rear axle. Stanley combines heading error with displacement at the front axle. The rear axle determines both lateral offset and the instant the vehicle crosses the finish line.

The results apply to this speed and these [controller settings](results/day2/config.json). A [separate study](docs/plan.zh-CN.md) will compare both controllers at 3 and 6 m/s on a circular arc, an S-bend and successive lane changes.

## Reproducibility and sources

[Reproduction notes](docs/reproduction.md) · [Model and controller tests](test_day2.py) · [Original example trajectories](results/day1/overview.png)

[phzphz/PythonRobotics](https://github.com/phzphz/PythonRobotics) builds on [PythonRobotics by Atsushi Sakai and contributors](https://github.com/AtsushiSakai/PythonRobotics/tree/ef64608ceb0012f2a0b3d532fddc80243e807cfa) with a shared vehicle model, a common finish line and tests for both controllers. The [source manifest](third_party/source.json) lists the original examples and supporting modules distributed under the [upstream MIT licence](third_party/PythonRobotics/LICENSE).
