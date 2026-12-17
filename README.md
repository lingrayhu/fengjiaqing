# 基于 ROS 2 的双机器人 Office 办公楼巡检与交通调度

## 启动仿真

### 根目录（双机器人巡检）

```bash
# 默认启动：Gazebo + RViz
./run_gazebo.sh

# 答辩演示：Gazebo + 中文面板 + RViz
./run_gazebo.sh --demo

# 只开 Gazebo、不开 RViz
./run_gazebo.sh rviz:=false

# 保留窗口，任务结束后不自动关闭
./run_gazebo.sh auto_shutdown:=false
```

等价的手动命令：

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths dual_inspection
source install/setup.bash
ros2 launch dual_inspection inspection.launch.py
```

### `fleet_inspection/`（三机器人，含自主建图）

```bash
cd fleet_inspection

# 三车巡检（不建图）
./run_gazebo.sh

# 三车演示
./run_gazebo.sh --demo

# 自主探索建图
./run_gazebo.sh --explore

# 自主建图 → 地图覆盖校验 → 三车巡检
./run_gazebo.sh --course
```

## 参数说明

`run_gazebo.sh` 后面追加 `参数:=值` 即可传给 launch。

### 根目录 `inspection.launch.py`

| 参数 | 默认值 | 说明 |
|---|---|---|
| `gui` | `false`（脚本中为 `true`） | 是否打开 Gazebo 界面 |
| `rviz` | `true`（脚本中为 `false`） | 是否打开 RViz |
| `dashboard` | `false` | 是否打开中文巡检面板 |
| `localization` | `world` | `world` 用 Gazebo 里程计；`amcl` 用激光 AMCL |
| `policy` | `dynamic` | 调度策略：`dynamic` 或 `fixed` |
| `auto_inject` | `true` | 自动提交 E3 加检任务 |
| `start_delay` | `0.0` | 启动后延迟开始（仿真秒） |
| `inject_delay` | `0.0` | 东区车到 E1 后延迟提交 E3（仿真秒） |
| `e2_dwell` | `4.0` | E2 核验停驻时长（仿真秒） |
| `auto_shutdown` | `false` | 任务完成后自动关闭 |
| `shutdown_delay` | `5.0` | 自动关闭前保留画面时长（秒） |
| `output_dir` | `./inspection_runs` | 运行记录输出目录 |
| `map_repo` | `rmf_demos` | Open-RMF `rmf_demos` 路径 |

### `fleet_inspection/` 各 launch

`inspection.launch.py` / `demo.launch.py`：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `gui` | `false`（demo 为 `true`） | 是否打开 Gazebo 界面 |
| `rviz` | `true` | 是否打开 RViz |
| `map` | 空 | 指定已保存的 Nav2 地图 YAML；留空则使用生成地图 |
| `map_repo` | `rmf_demos` | Open-RMF `rmf_demos` 路径 |
| `localization` | `world` | `world` 或 `amcl` |
| `policy` | `dynamic` | 调度策略：`dynamic` 或 `time_only` |
| `auto_inject` | `true` | 自动提交 E3 加检任务 |
| `start_delay` | `0.0`（demo 为 `3.0`） | 启动后延迟开始（仿真秒） |
| `inject_delay` | `0.0` | 东区车到 E1 后延迟提交 E3（仿真秒） |
| `assignment_interval` | `0.0`（demo 为 `1.5`） | 任务分配间隔（秒） |
| `battery3` | `27.0` | robot3 初始电量 |
| `e2_dwell` | `4.0`（demo 为 `17.0`） | E2 核验停驻时长（仿真秒） |
| `formation` | `false`（demo 为 `true`） | 巡检后执行编队并返回 |
| `auto_shutdown` | `false`（demo 为 `true`） | 任务完成后自动关闭 |
| `shutdown_delay` | `5.0`（demo 为 `12.0`） | 自动关闭前保留画面时长（秒） |
| `output_dir` | `./inspection_runs` | 运行记录输出目录 |

`mapping.launch.py`：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `gui` | `true` | 是否打开 Gazebo 界面 |
| `rviz` | `true` | 是否打开 RViz |
| `autonomous` | `false` | 是否启动自主探索 |
| `exploration_output` | `./exploration` | 建图结果输出目录 |
| `max_exploration_seconds` | `420.0` | 最长探索时间（秒） |
| `map_repo` | `rmf_demos` | Open-RMF `rmf_demos` 路径 |

`course.launch.py`：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `gui` | `true` | 是否打开 Gazebo 界面 |
| `rviz` | `true` | 是否打开 RViz |
| `formation` | `true` | 巡检后执行编队并返回 |
| `max_exploration_seconds` | `420.0` | 最长探索时间（秒） |
| `output_dir` | `./inspection_runs` | 运行记录输出目录 |
| `map_repo` | `rmf_demos` | Open-RMF `rmf_demos` 路径 |
