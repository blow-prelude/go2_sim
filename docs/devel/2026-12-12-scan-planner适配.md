# SCAN-Planner 接入 go2_sim_ws 的适配设计

## 1. 背景与目标

上游 `SCAN-Planner-Pure-ROS2`（`src/nav/scan_planner`）是独立工作空间里的交互式规划演示：RViz 里手点全局路径、手点障碍物、手给初始位姿。本工作空间已有 Go2 / Go2w 仿真、FASTLIO2 建图与 PGO 位姿图，因此需要把它接进现有链路，并保证 `./build.sh` 直接可编译。

目标：

1. 单包构建：`./build.sh` 即可编译 `scan_planner`，无需额外脚本或参数。
2. 输入适配：位姿来自 TF，障碍物来自 SLAM 世界点云，保留 RViz 交互作为无 SLAM 时的降级输入。
3. 输出适配：以 `nav_msgs/Path` 形式给出规划轨迹，供后续控制器使用。

## 2. 边界与职责

- **算法层**（`src/nav/scan_planner/planner/`）：保持纯 C++ 模块（`local_map` / `path_searching` / `bspline_opt` / `scan_planner`），通过 `PlannerInterface` 暴露路径、障碍物、地图初始化与规划调用，不感知仿真器、机型与话题命名。
- **节点层**（`src/nav/scan_planner/src/`）：只做 ROS 消息与算法结构之间的转换，包括坐标系变换、点云过滤降采样、参数装配、可视化发布。
- 算法库不新增全局状态，节点不直接改 `GridMap` 内部结构。

## 3. 接口契约

### 3.1 输入

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/clicked_point` | `geometry_msgs/PointStamped` | 依次打点，组成全局参考折线 |
| `/goal_pose` | `geometry_msgs/PoseStamped` | 沿用上游语义：作为障碍物点 |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | 手动位姿，收到后关闭 TF 位姿来源 |
| `/trigger_plan` | `std_msgs/Bool` | `true` 允许规划并触发一次，`false` 停止规划 |
| `obstacle_cloud_topic`（默认 `/fastlio2/world_cloud`） | `sensor_msgs/PointCloud2` | SLAM 世界点云，按高度过滤、按分辨率二维降采样后作为障碍物 |
| `global_path_topic`（默认 `/pct_path`） | `nav_msgs/Path` | 全局规划器输出的参考路径；`use_global_path:=true` 时替代 `/clicked_point` 打点 |

### 3.2 输出

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `plan` | `nav_msgs/Path` | 优化后的轨迹（规划坐标系下），供控制器/跟踪模块消费 |
| `cmd_vel`（默认 `/cmd_vel`） | `geometry_msgs/Twist` | 局部轨迹跟踪得到的速度指令，`publish_cmd_vel:=true` 时发布 |
| `visual_global_path` | `nav_msgs/Path` | 全局参考折线 |
| `visual_local_trajectory` | `nav_msgs/Path` | 优化后轨迹（可视化副本） |
| `trajectories` | `visualization_msgs/MarkerArray` | A* 搜索路径 |
| `visual_obstacles` / `inflated_cloud` | `sensor_msgs/PointCloud2` | 输入障碍物 / 膨胀后体素 |
| `inflated_voxel_marker` / `inflated_voxel_edges` | `visualization_msgs/Marker` | 膨胀体素与边框 |

### 3.3 坐标系

- `frame_id`：规划坐标系，默认 `map`；只跑 FASTLIO2 而无 PGO 时用 `lidar`。
- `robot_frame`：SLAM TF 链末端，默认 `body`（`map -> lidar -> body`）。
- 点云 `header.frame_id` 与 `frame_id` 不一致时，先查 TF 后逐点变换；查不到则丢弃该帧并限频告警，不做静默兜底。

## 4. 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `frame_id` | `map` | 规划坐标系 |
| `robot_frame` | `body` | 位姿来源 frame |
| `use_tf_pose` | `true` | 用 TF 更新当前位姿 |
| `use_obstacle_cloud` | `true` | 用点云替换 RViz 手点障碍物 |
| `obstacle_cloud_topic` | `/fastlio2/world_cloud` | 障碍物点云话题 |
| `obstacle_min_z` / `obstacle_max_z` | `0.25` / `1.2` | 障碍物高度过滤（剔除地面与高层结构） |
| `obstacle_cloud_resolution` | `0.1` | 障碍物二维降采样分辨率 |
| `max_vel` / `max_acc` / `max_jerk` | `2.0` / `3.0` / `4.0` | 轨迹优化物理约束 |
| `replan_period` | `1.0` | 两次规划最小间隔，秒 |
| `map_resolution` | `0.1` | 局部地图体素边长 |
| `map_x_size` / `map_y_size` / `map_z_size` | `50` / `50` / `5` | 局部地图尺寸（米） |
| `map_inflate_radius` | `0.5` | 障碍物膨胀半径，Go2 机身半径约 0.35 m |
| `use_global_path` | `false` | 是否改用全局路径话题作为参考路径 |
| `local_path_horizon` | `10.0` | 局部规划截取的参考路径长度（米），0 表示使用整条全局路径 |
| `publish_cmd_vel` | `false` | 是否发布速度指令 |
| `cmd_vel_topic` | `/cmd_vel` | 速度指令话题 |
| `cmd_vel_rate` | `20.0` | 跟踪控制频率（Hz） |
| `lookahead_distance` | `0.6` | 纯追踪前视距离（米） |
| `goal_tolerance` | `0.35` | 到达终点判定半径（米） |
| `max_linear_vel` / `max_angular_vel` | `0.6` / `1.0` | 线速度（m/s）与角速度（rad/s）上限 |
| `angular_gain` | `1.5` | 角速度比例增益 |
| `heading_tolerance` | `0.8` | 允许边走边转的最大航向误差（rad），超过则原地转向 |
| `slow_down_distance` | `1.0` | 终点前减速距离（米） |

参数非法时（如 `obstacle_min_z >= obstacle_max_z`、非正尺寸/分辨率）在构造阶段抛出异常，避免以错误配置运行。

## 5. 规划触发

上游只在 `/initialpose` 回调里置位重规划标志，导致必须依赖手点位姿才能出轨迹。适配后：任一路径点、障碍物、点云或位姿输入更新都会置位，并由 `replan_period` 限频；`/trigger_plan false` 可整体暂停。规划前若参考路径点少于 2 个则跳过并限频告警，避免 `PlannerInterface::makePlan` 越界访问。

## 6. 构建

- 顶层 `CMakeLists.txt` 改为 ament 规范：`project()` 在前，按依赖顺序 `add_subdirectory`，用 `PROJECT_SOURCE_DIR` 取代相对路径，安装 `motion_plan`、launch 与 rviz 配置。
- 依赖在 `package.xml` 中显式声明（`rclcpp`/`tf2`/`tf2_ros`/各类消息/`eigen`/`boost`）。
- 构建入口仍是根目录 `./build.sh`（`colcon build --symlink-install`），无需额外步骤。
- `planner/bspline_opt`、`planner/path_searching` 内的 `package.xml` 是上游遗留，实际由 `add_subdirectory` 作为普通 CMake 子目录编译，colcon 不会将其识别为独立包。

## 7. 验证方案

1. `./build.sh --packages-select scan_planner` 编译通过。
2. `./build.sh` 全量构建通过。
3. 无仿真烟测：发布 `map -> body` 静态 TF 与合成点云，`/clicked_point` 打两点后应在 `/plan` 上收到轨迹，`/inflated_cloud` 非空。
4. 仿真联调：`sim_mapping.launch.py` 起仿真与 SLAM，再起 `scan_planner.launch.py`，确认位姿来自 TF、障碍物来自 `world_cloud`。

## 8. 已知限制

- 输出为几何路径，不含时间分配与速度剖面；速度指令由节点内的前视点跟踪给出，不是 B 样条的时间参数化结果。
- `/goal_pose` 仍按上游语义作为障碍物输入；真正的目标点需用 `Publish Point` 打点给出。
- 规划为一次性全量重算 + 前视点跟踪，没有滚动局部优化与碰撞恢复；局部轨迹末端用完时会请求下一段规划，期间会短暂停车。

## 9. 导航栈局部规划（仅 Go2）

### 9.1 数据流

```
RViz Publish Point → pct_planner（全局 A*+优化） → /pct_path
   → scan_planner（局部视界裁剪 + B 样条优化，避障） → /plan
   → 纯追踪（20 Hz） → /cmd_vel
   → bringup/control_input_adapter → /control_input → rl_quadruped_controller
```

- 全局与局部规划共用 `map` 坐标系；`map -> lidar` 由 `localizer` 提供，`lidar -> body` 由 `fastlio2` 提供，局部规划以 `map -> body` 作为当前位姿。
- 局部规划只在 `local_path_horizon`（默认 10 m）范围内取参考路径，避免长距离全局路径让 B 样条优化规模失控；机器人前进后按 `replan_period`（0.5 s）重新以当前位姿为起点规划。
- 到达判定以 `pct_path` 的终点为准（`goal_tolerance`），到达后发布零速并保持；新全局路径会重置跟踪与到达状态。
- 局部轨迹走到末端但未到全局终点时发布零速并立即请求下一段规划，避免停在局部视界边界。

### 9.2 跟踪与安全

- 最近点向前搜索 + 前视点纯追踪：`v = max_linear_vel * (1 - 0.5*|err|/heading_tolerance)`，终点前 `slow_down_distance` 内线性减速；`ω = clamp(angular_gain * err, ±max_angular_vel)`。
- 航向误差超过 `heading_tolerance` 时线速度置零，先原地转向。
- 位姿或局部轨迹不可用、到达终点、规划被 `/trigger_plan false` 暂停时，持续发布零速 `Twist`，避免控制器保持上一帧指令。

### 9.3 启动

```bash
# 终端 A：仿真（Go2 默认 RL 控制器，自动进入模式 3）
ros2 launch bringup sim.launch.py rviz:=false
# 终端 B：导航栈（LIO + 重定位 + 全局规划 + 局部规划 + RViz）
ros2 launch bringup nav.launch.py
```

- `local_planner:=false` 只跑全局规划；`local_max_vel`、`local_inflate_radius` 调整线速度上限与障碍物膨胀半径。
- 只适配 Go2：使用 `base_link`/`body` 链与 `/cmd_vel` 入口；Go2w 未接入局部规划。

### 9.4 验证

- `./build.sh --packages-select scan_planner bringup` 通过。
- 无仿真烟测：静态 `map -> lidar -> body` + 合成 `world_cloud` + 一条 11 点的 `/pct_path`，得到 16 点 `/plan`，`/cmd_vel` 以 20 Hz 输出，`linear.x` 达到 0.6 m/s 上限。
- 全链路联调（真实 `nav.launch.py`，静态 TF 代替 LIO/localizer）：一次 `Publish Point` 后 pct 输出 10 点 `/pct_path`，`scan_planner` 规划出 `/plan`，`/cmd_vel` 达 0.59 m/s（20 Hz）。
- 顺带修复 `discretize_trajectory`：原实现对线段长度小于重采样间隔（默认 0.2 m）的段不插入任何点，导致 pct 这类密集全局路径被截成单点、规划被跳过；现在每段至少输出终点。
- 仿真联调：`sim.launch.py rviz:=false` + `nav.launch.py` 后单击一次目标点，`/plan` 与 `/cmd_vel` 正常，机器狗按局部轨迹避障行进。
