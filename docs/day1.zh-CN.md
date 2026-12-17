# 两个原始示例的终点判定

[Haozhe Peng · @phzphz](https://github.com/phzphz) · [项目首页](../README.md) · [直线纠偏实验](day2.zh-CN.md)

两次仿真结束时，控制器都已选中最后一个路径点，后轴却分别距终点 **4.26 m** 和 **1.73 m**。这个差异影响实验的结束时间，也决定了轨迹中哪些数据会纳入评分。

![两份示例的后轴轨迹与速度。空心圆为末帧后轴位置，橙色叉号为参考路终点。](../results/day1/overview.png)

图中虚线表示参考路径，实线表示后轴轨迹。实心圆是起点，空心圆是仿真结束时的后轴位置，橙色叉号是道路终点。

| 原始设置与运行结果 | Pure Pursuit | Stanley |
|---|---:|---:|
| 参考路径 | 振幅递增的正弦曲线 | 由五个控制点生成的三次样条 |
| 目标速度 | 10 km/h | 30 km/h |
| 后轴起点 (x, y)，m | (−1.45, −3) | (0, 5) |
| 初始航向 | 0° | 20° |
| 前轮转角上限 | ±45° | ±30° |
| 状态更新次数 | 404 | 273 |
| 仿真时长 | 40.4 s | 27.3 s |
| 最后目标索引 / 末点索引 | 99 / 99 | 2033 / 2033 |
| 末帧后轴到终点的直线距离 | 4.26 m | 1.73 m |

## 目标点与后轴位置

[Pure Pursuit](../third_party/PythonRobotics/PathTracking/pure_pursuit/pure_pursuit.py) 在车辆前方选取目标点。原程序的状态位置沿车头方向比后轴靠前半个轴距。起步时，状态横坐标为 0，后轴横坐标为 −1.45 m。

[Stanley](../third_party/PythonRobotics/PathTracking/stanley_control/stanley_control.py) 用后轴中心记录车辆位置，再沿车头方向加一个轴距，得到用于选点的前轴位置。前轴接近末点时，后轴仍可能离终点几米。

两份示例都在目标索引到达末点或仿真超时后结束。上游断言只检查索引上界。[复现实验](../run_day1.py) 额外核对末点索引、100 s 时限、采样间隔和数值有效性。

后轴到终点的直线距离同时受纵向位置和横向偏差影响。车辆即使恰好位于参考线上，也可能离终点很远。因此，后续实验以**后轴过线**判定完成，以**后轴到整条参考路径的最近距离**衡量跟踪误差。两份原始示例的路况和车速也不同，表中的终点距离无法用于控制器排名。

## 起步时的航向变化

两个程序都先用当前车速更新位置和航向，再更新速度。起步时车速为零，因此第一个 0.1 s 内车头方向不变。第二步，Pure Pursuit 的步首速度约为 0.278 m/s，前轮向左转 45°，航向增加约 0.55°。Stanley 的前轮向右转 30°，航向从 20° 减小到约 19.05°。

[Pure Pursuit 轨迹](../results/day1/pure_pursuit.csv)和 [Stanley 轨迹](../results/day1/stanley_control.csv) 均含初始帧。图中坐标取自 `rear_x_m` 与 `rear_y_m`，航向列 `yaw_rad` 使用弧度。两车均在 2.9 s 首次达到各自目标速度的 95%。

[原始结果](../results/day1/summary.json) · [上游版本](../third_party/source.json) · [MIT 许可](../third_party/PythonRobotics/LICENSE) · [运行环境](reproduction.md)
