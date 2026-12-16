# Open-RMF Office 三车巡检与电量调度

本仓库有两个独立的 Git 分支。`two-robot-baseline` 保留原双车答辩版，`three-robot-battery` 是三车实验版。仓库上级目录中的双车工程仍可用原脚本启动。

## 启动

在本仓库目录构建并启动：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths dual_inspection
source install/setup.bash
ros2 launch dual_inspection demo.launch.py
```

`demo.launch.py` 同时打开 Gazebo 和 RViz。执行命令的终端显示逐轮候选、选车、补能、通道放行和任务结果。默认在三车就绪 3 秒后逐条分配首轮路线，三车归位后保留仿真画面 12 秒，结果写入 `inspection_runs/`。

也可运行 `./run_gazebo.sh --desktop` 打开独立的「ROS 2 三车调度」终端，或运行 `./run_gazebo.sh --demo` 在当前终端只显示调度和启动错误。两个脚本入口都调用同一个 `demo.launch.py`，并额外保存完整启动日志。

依赖 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic、Nav2、RViz 和 `python3-pil`。Office 地图来自 [Open-RMF rmf_demos](https://github.com/open-rmf/rmf_demos/tree/main/rmf_demos_maps/maps/office)。运行脚本会查找本目录或上级目录里的 `rmf_demos`，直接执行 launch 时默认读取当前目录的 `rmf_demos`，也可以显式指定 `map_repo:=/path/to/rmf_demos`。Office 的 Gazebo Classic 转换裁掉西侧会议室和西北储物区，用实体墙封住与巡检区域相连的入口及最外侧的大门。中部工位和隔断合为一个连续矩形障碍。周边保留 9 个合并后的家具障碍块，门洞和车辆出入口留有通行空间。Gazebo 激光与 Nav2 地图使用同一障碍布局。

## 键盘遥控建图

先结束正在运行的三车仿真。在项目目录加载 Humble 和本工作区，再启动单车建图：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch dual_inspection mapping.launch.py
```

另开一个终端启动遥控。保持该终端有焦点，用小写 `i` 前进、`j` / `l` 原地转向、逗号后退、`k` 停车。仿真雷达发布 `/robot1/scan`，SLAM Toolbox 结合仿真里程计持续生成 `/map`，RViz 实时显示建图结果。

```bash
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/robot1/cmd_vel -p speed:=0.23 -p turn:=0.65
```

沿主通道和南侧通道绕一圈，扫过东、西两区的巡检点、候车点和停靠区，再回到起点附近停车。保持建图节点运行，在项目目录的第三个终端保存：

```bash
source /opt/ros/humble/setup.bash
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f "$PWD/maps/office_slam" --fmt pgm \
  --ros-args -p use_sim_time:=true -p map_subscribe_transient_local:=true -p save_map_timeout:=5.0
```

成功保存后关闭建图和遥控，再用这张地图启动巡检：

```bash
ros2 launch dual_inspection demo.launch.py map:="$PWD/maps/office_slam.yaml"
```

如果建图时设置了 `ROS_DOMAIN_ID` 或 `ROS_LOCALHOST_ONLY`，遥控和保存终端需使用相同值。巡检点沿用 Office 坐标，所以建图后应先核对 SLAM 地图与 Gazebo 坐标是否对齐，并确认两条通道的覆盖情况。

## 演示流程

1. 首轮路线池按 E4→E5→W4、W1→W2、E1→E2→W3 的顺序放出巡检路线。每轮都比较三台车到该路线首站的预计用时，以及完成首站后返航的电量余量。每台车首轮只领一条路线，以便三个区域并行巡检。终端显示三位候选的预计用时、当前电量、返航余量及选车结果。
2. 加检 E3 进入任务池。默认策略先筛掉预计完成加检后返航余量低于 22% 的候选车，再从其余候选中选择预计完成最早的一台。
3. 车辆每次出发前评估完成下一任务并返回充电点所需电量。余量不足时先回自己的充电点，仿真补能至 78%，再让三台车重新评估尚未开始的下一站。默认演示中 03 先到东侧 E4，再回充并参与 E5 的复评。完成东侧 E5 后，03 就地申请南侧通道，获准后直接去西侧 W4 交叉核验。02、03 返航时按抵达西侧候车点的顺序预约主通道和东侧共享路段。默认路线中，03 先完成 W4 并先返航。03 驶入东南设备间后，调度节点按实时位姿释放东侧预约，02 随后驶向东北停靠点。RViz 默认使用黑白占据栅格与俯视导航视图，按车色显示三台车的朝向、激光点和 Nav2 全局路径。圆环标出任务目标。各车局部代价地图和车体轮廓可在 Displays 中展开启用。默认 Office 底图在 RViz 将墙外显示为灰色，Nav2 的导航栅格仍将该区域标为不可通行。03 初始电量可用 `battery3:=百分比` 调整。
4. 九个巡检点完成、三车归位后，终端汇总任务时间和三车终点电量。

仿真电量以实际里程计距离和仿真时间累计，常量定义在 `energy.py`。预测用估算路线、设计速度和距离余量，电量按运动每米 1.35 个百分点、固定消耗每仿真秒 0.035 个百分点建模。充电是到点后的仿真补能，每仿真秒 5 个百分点。

## 现场展示 ROS 2 接口

默认自动下发 E3。现场演示 Service 时，用 `ros2 launch dual_inspection demo.launch.py auto_inject:=false`，在另一个终端加载 Humble 环境后执行：

```bash
source /opt/ros/humble/setup.bash
ros2 node list
ros2 action list -t
ros2 topic echo /robot3/battery_state --field percentage --once
ros2 service call /inspection/request_priority std_srvs/srv/Trigger '{}'
```

## ROS 2 接口与验证

- 三套导航和传感器分别运行在 `/robot1`、`/robot2`、`/robot3`。三车分别发布 `sensor_msgs/msg/BatteryState` 到各自的 `battery_state`，其中 `percentage` 范围为 0 到 1。
- 调度节点通过 Nav2 `NavigateToPose` 和 `FollowPath` 下发目标。运行状态发布到 `/inspection/status`，RViz 通过 `/inspection/markers` 查看三车朝向和任务目标，通过各车的 `plan` 话题查看 Nav2 规划。
- `events.csv` 记录首轮路线、加检、补能后复评的候选估计与选车、通行、去充电、开始充电和补能完成事件。 `summary.json` 给出完成任务、归位、冲突记录、行驶距离、各车终点电量和充电次数。
- `policy:=time_only` 只在加检选车阶段按预计完成时间排序。出发前的电量检查、充电和通道协调仍执行，便于观察选车阶段纳入电量的影响。

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH="dual_inspection:$PYTHONPATH" python3 -m unittest discover -s dual_inspection/test -v
```
