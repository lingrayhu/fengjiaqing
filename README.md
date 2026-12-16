# 基于 ROS 2 的双机器人 Office 办公楼巡检与交通调度

课程项目 10。两台差速机器人在 [Open-RMF Office](https://github.com/open-rmf/rmf_demos/tree/main/rmf_demos_maps/maps/office) 办公楼内完成巡检、临时加检与通行协调。项目读取工作区 `rmf_demos` 中的原始 L1 墙体、楼层轮廓和家具坐标，生成 Gazebo Classic 场景与同坐标系的 Nav2 栅格。家具使用对应位置的简化模型，门洞常开。车队调度由本项目 ROS 2 节点执行。

## 场景与验收

- Gazebo 中，**黄色**地面线表示主通道，**蓝色**表示南侧绕行，**绿色**表示常规点，**红色**表示临时加检 E3。地面标记是可视模型，没有碰撞体。
- **西区**有 W1、W2 两个常规巡检点，以及由东区机器人完成的交叉核验点 W3。**东区**有 E1、E2 两个常规巡检点及临时任务点 E3。
- 开始后，两车并行前往 W1 和 E1。默认在东区车到达 E1 并开始设备核验时提交 E3。调度节点打印两车的预计完成时间，并把 E3 插到所选车辆的待执行队列首位。车辆先完成正在执行的任务。
- 跨区前，车辆驶入本侧为它单独设置的候车点。主通道空闲时按候车顺序放行。走廊已占用时，动态策略比较预计等待和绕行耗时，并可以选择南侧绕行路线。主通道在持有车辆到达出口且定位确认驶离后释放。
- RViz 显示巡检点、两车轨迹、当前任务、主通道占用和任务完成状态。五个常规与核验点、一个临时任务点全部完成后，两车回到各自起点。现场演示使用这一正常流程。

## 答辩演示

```bash
./run_gazebo.sh --demo
```

同时启动 Gazebo、中文巡检面板和 RViz。只需 Gazebo 和中文面板时可追加 `rviz:=false`。面板用实时 ROS 2 数据展示两车位置、任务队列、加检预计完成时间、通道占用和最近一次等待或绕行的决策。双车就绪后先显示真实位姿并倒数 3 秒，再开始巡检。这个模式采用已跑通绕行的 E2 核验时长，双车归位后保留结果画面 12 秒。需要现场点击提交加检时，可追加 `auto_inject:=false`。手动提交时机可能改变两车的接单与通行次序。

## 启动

使用 Ubuntu 22.04、ROS 2 Humble、Gazebo Classic、Nav2 和 RViz。已有依赖时，可在本机桌面终端运行 `./run_gazebo.sh`。脚本会构建项目、打开 Gazebo 界面，并将构建、启动和任务日志集中写入 `inspection_runs/gazebo-<运行时间>/`。两车归位并保存结果后，脚本默认保留画面 5 秒再自动关闭仿真。可用 `shutdown_delay:=10.0` 延长展示时间，或用 `auto_shutdown:=false` 保留窗口。运行启动命令时也可以分别控制 Gazebo 和 RViz：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths dual_inspection
source install/setup.bash
ros2 launch dual_inspection inspection.launch.py
```

程序默认从项目目录的 `rmf_demos/` 读取 Office 源地图。使用其他位置的 Open-RMF 仓库时追加 `map_repo:=/path/to/rmf_demos`。

`./run_gazebo.sh` 默认打开 Gazebo。追加 `rviz:=true` 可同时查看巡检编号、通道占用、车辆轨迹和任务状态。直接使用 `ros2 launch` 时默认开启 RViz，追加 `gui:=true` 打开 Gazebo。Gazebo 默认用仿真里程计定位，激光仍供 Nav2 局部避障使用。需要练习激光 AMCL 时可用 `localization:=amcl`。

手动演示加检时，启动命令加 `auto_inject:=false`，等两车开始工作后在另一个已加载 ROS 环境的终端提交 E3：

```bash
ros2 service call /inspection/request_priority std_srvs/srv/Trigger '{}'
ros2 topic echo /inspection/status --field data
```

现场复测绕行分支时，可以给脚本追加 `e2_dwell:=17.0`，延长 E2 核验，让两车更接近同时申请跨区。

默认自动加检时，`inject_delay:=3.0` 表示从东区车抵达 E1 起延迟 3 秒提交。需要检查另一种调度策略时，用同一场景重新启动并加 `policy:=fixed`。固定策略由东区车接收 E3，所有跨区行程都排队使用主通道。动态策略按预计完成时间分配 E3，并允许按通行成本改走南侧绕行路线。两种策略同时改变了任务分配和选路规则，整体对比反映两项变化的合计影响。

## ROS 2 接口与记录

| 项目 | 接口 |
|---|---|
| 机器人识别与定位 | `/robot1`、`/robot2` 各自运行 Nav2 和传感器发布器，共享地图坐标系，并分别使用有前缀的 odom、base_link 和 laser 帧。默认由 Gazebo 世界里程计提供位姿，激光数据仍用于局部代价地图。 |
| 单车导航和跨区路线 | Nav2 `NavigateToPose` 驶向巡检点或路线入口。获得通行条件后，用 `FollowPath` 执行指定的通道路径。调度节点接收导航距离反馈和执行结果。 |
| 调度和状态 | `/inspection/request_priority` 提交 E3，`/inspection/status` 发布两车状态与队列，`/inspection/markers` 发布 RViz 标记。 |
| 运行结果 | `inspection_runs/<运行时间>/events.csv` 记录任务与通行事件，`summary.json` 给出加检响应时间、候车等待时间、总完工时间和各点完成记录。用 `output_dir:=目录` 指定输出位置。 |

巡检以到点后停驻确认为任务完成条件，其中 E1 用较长停驻模拟设备核验。加检响应时间从提交 E3 到 E3 核验完成。候车等待时间从到达候车点计至取得主通道许可或获派南侧绕行路线。时间均使用 Gazebo 仿真时钟。

## 验证

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH="dual_inspection:$PYTHONPATH" python3 -m unittest discover -s dual_inspection/test -v
```

离线回归测试使用模拟的 Action 回调，覆盖两种策略的完整任务流、等待与绕行决策，以及定位确认出口后才释放主通道。Gazebo 与 Nav2 的整场联调用本机桌面终端运行。

开源参考包括 [Nav2](https://github.com/ros-navigation/navigation2)、[Open-RMF 演示](https://github.com/open-rmf/rmf_demos) 和 [Open-RMF 交通管理](https://github.com/open-rmf/rmf_traffic)。项目直接调用 Nav2，车队调度和走廊预约由本课程项目实现。
