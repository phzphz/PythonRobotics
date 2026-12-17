# 第 1 天｜读懂两辆车怎样选择方向

2026-12-16。两份原始示例均在 100 秒的仿真上限内选中了各自最后一个目标点。下面这张图能检验代码有没有按预期运行。由于路线、初始姿态和转向能力不同，暂时无法判断谁跟得更准。

![上排为 Pure Pursuit，下排为 Stanley。左边是后轴轨迹，右边是速度。](../results/day1/overview.png)

左图的虚线是参考路，实线是后轴中心走过的路。实心圆是起点，空心圆是仿真结束时的后轴，橙色叉号是道路终点。右图的横轴是仿真时间。

| 观察项 | Pure Pursuit | Stanley |
|---|---:|---:|
| 目标速度 | 10 km/h | 30 km/h |
| 参考路径 | 振幅逐渐增大的正弦曲线 | 5 个控制点生成的三次样条 |
| 后轴起点 (x, y)，m | (−1.45, −3) | (0, 5) |
| 初始车头方向 | 0° | 20° |
| 最大前轮转角 | ±45° | ±30° |
| 更新次数 | 404 | 273 |
| 仿真时长 | 40.4 s | 27.3 s |
| 最后目标索引 / 末点索引，从 0 开始 | 99 / 99 | 2033 / 2033 |
| 末帧后轴到道路终点的直线距离 | 4.26 m | 1.73 m |

**先看空心圆和叉号。** Pure Pursuit 在车辆前方寻找目标，Stanley 用前轴找最近点。它们都可能在后轴到达终点之前选到末点。表中最后一行量的是到某一个点的距离。即使车辆完全沿路线行驶，它也可能离终点还有几米。第 4 天要评价的横向误差量的是到整条参考路线的最近距离。

两份源代码结尾都只断言目标索引没有超过末点索引。超时也能满足这个条件。[复跑脚本](../run_day1.py) 额外检查了最后目标索引、时间上限、时间步长和数值是否有限。第 2 天共用车辆模型时，还要独立判断后轴何时过终点线。

**把一次转向拆开看。** 每隔 0.1 秒，控制器根据当前位置和参考路给出前轮转角 δ。车身按当前车速 v 和轴距 L 更新航向，单步航向变化为 v × tan(δ) × 0.1 / L 弧度。车轮转动和车头转动是两件事。车速为零时，即使前轮已经打角，车头也暂时不会旋转。

- [Pure Pursuit 第 95、129 行](../third_party/PythonRobotics/PathTracking/pure_pursuit/pure_pursuit.py) 从后轴向前找目标，再根据车头和目标方向的夹角转向。前视距离为 2.0 + 0.1 × v 米，其中 v 用 m/s。如果沿用这条公式，3 m/s 看向约 2.3 m 处，6 m/s 看向约 2.6 m 处。离散路点和路径边界会影响实际距离。
- [Stanley 第 77、113 行](../third_party/PythonRobotics/PathTracking/stanley_control/stanley_control.py) 先算车头与路的方向差，再加上前轴横向偏移带来的纠正量。车头已经与路平行时，侧向偏移仍会让它打方向。以 1 m 偏移为例，增益 0.5 时，横向项的大小从 3 m/s 时约 9.46° 降到 6 m/s 时约 4.76°。这是代入公式的例子，正式实验还要看完整轨迹。

**读 CSV 的小练习。** 对照 [Pure Pursuit 状态](../results/day1/pure_pursuit.csv) 和 [Stanley 状态](../results/day1/stanley_control.csv) 前两行。初始车速都为零，第一步先用旧速度更新位置，再更新速度，所以 0.1 秒时位置仍没变。两车均在 2.9 秒时首次达到各自目标速度的 95%。

**动手验算前两步。** 打开 Pure Pursuit 的 CSV，先看前 3 条记录。航向列 `yaw_rad` 的单位是弧度。下表的前轮角取自对应控制周期的 `State.update`，其余状态取自 CSV。

| 时段 | 步首速度 | 施加的前轮角 | 步末车头方向 |
|---|---:|---:|---:|
| 0.0 至 0.1 s | 0 m/s | 向左 45° | 0° |
| 0.1 至 0.2 s | 0.2778 m/s | 向左 45° | 约 0.55° |

第二步的车头转角约为 0.2778 × tan(45°) × 0.1 / 2.9 = 0.00958 弧度，也就是 0.55°。CSV 第三条记录的航向应当与此一致。试着把步首速度换成第一步的 0，再算一次，就能解释第一步车头为什么没转。

再换到 Stanley。其前轮起步时向右转 30°，初始航向为 20°。先预测 0.2 秒时的航向会增加还是减小，再把对应的 `yaw_rad` 乘以 180 / π 核对。两份示例的前轮转角上限不同，不能根据这两步给控制器排名。

Pure Pursuit 记下的状态位置比后轴沿车头方向靠前半个轴距。车头朝右时，初始状态 x 为 0，后轴 x 为 −1.45 m。Stanley 以状态位置为后轴，再加一个轴距求前轴。看图时两个示例统一取 CSV 的 `rear_x_m` 和 `rear_y_m`。两份原始仿真仍各用自己的运动更新方式。

**复跑记录。** 本次使用 Windows 11 x64、Python 3.13.1、NumPy 2.3.4、SciPy 1.17.1、Matplotlib 3.10.7。项目根目录的 PowerShell 可直接运行下面这条命令。其他设备先按 [README](../README.md) 安装依赖。

```powershell
.\.venv\Scripts\python.exe .\run_day1.py
```

程序以无窗口方式调用原版 `main()`，通过 Python 的 `sys.setprofile` 在函数返回时读取上游的历史数组。它依赖当前版本的变量名。运行结果包括两份状态 CSV、两份参考路径 CSV、[汇总 JSON](../results/day1/summary.json) 和 [轨迹速度图](../results/day1/overview.png)。每份状态记录包含初始帧，因此记录数比更新次数多 1。

如果想跟着小车观察转向，在有图形界面的 PowerShell 里任选一条运行。第一份上游示例可以用空格暂停或继续。

```powershell
.\.venv\Scripts\python.exe .\third_party\PythonRobotics\PathTracking\pure_pursuit\pure_pursuit.py
.\.venv\Scripts\python.exe .\third_party\PythonRobotics\PathTracking\stanley_control\stanley_control.py
```

上游为 [Atsushi Sakai 等贡献者的 PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics/tree/ef64608ceb0012f2a0b3d532fddc80243e807cfa)，提交为 `ef64608ceb0012f2a0b3d532fddc80243e807cfa`。保留了两份示例、两个辅助模块及 [MIT 许可](../third_party/PythonRobotics/LICENSE)。可在[版本清单](../third_party/source.json)核对各文件的 SHA-256。

下一步按[五天方案](plan.zh-CN.md)验证直线。先想象车辆朝 x 正方向开、车头与道路平行、后轴在道路左侧 1 m。两种控制器的第一次转向都应朝右。可以在[第 2 天的记录](day2.zh-CN.md)里核对这个预测。
