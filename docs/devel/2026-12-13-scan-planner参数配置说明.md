# SCAN-Planner 参数配置与调参指南

## 1. 配置文件与生效机制

- **唯一参数文件**：`src/nav/scan_planner/config/scan_planner.yaml`
- **构建安装**：`./build.sh` 使用 `--symlink-install` 将 `config/` 链接到 `install/scan_planner/share/scan_planner/config/scan_planner.yaml`。修改 YAML 后**无需重新编译**，重启节点即可生效。
- **严格 Fail-Fast**：C++ 节点不再硬编码数值默认值。若直接运行 `ros2 run scan_planner motion_plan` 而不加载 YAML（或 YAML 中缺少必需字段 / 存在越界值），节点会在启动阶段直接抛出异常退出。
- **Launch 覆盖边界**：
  - `ros2 launch scan_planner scan_planner.launch.py`：仅保留 `params_file`、`use_rviz`、`use_sim_time` 三个入口参数，数值参数完全由 YAML 决定。
  - `ros2 launch bringup nav.launch.py`：加载 YAML（可用 `local_planner_config:=<path>` 指定自定义 YAML），仅在 launch 层覆盖集成契约（`use_sim_time`、`frames.planning`、`frames.robot`、`frames.use_tf_pose`、`inputs.*`、`tracker.publish_cmd_vel`、`tracker.cmd_vel_topic`）。
- **运行期读写（ROS 参数服务器）**：
  - 节点名称：`/scan_planner_interactive_node`
  - 查看所有参数：`ros2 param list /scan_planner_interactive_node`
  - 读取单个参数：`ros2 param get /scan_planner_interactive_node map.inflate_radius`
  - 动态修改参数（所有调参类数值参数支持即时生效，见下表）：
    ```bash
    ros2 param set /scan_planner_interactive_node map.inflate_radius 0.35
    ros2 param set /scan_planner_interactive_node optimizer.lambda_collision 1500.0
    ros2 param set /scan_planner_interactive_node tracker.max_linear_vel 0.8
    ```
  - 标记为「运行期只读」的结构参数（`frames.*`、`inputs.*`、`tracker.publish_cmd_vel`、`tracker.cmd_vel_topic`、`tracker.cmd_vel_rate`）在运行期调用 `ros2 param set` 会被拒绝，需修改 YAML 或 launch 参数后重启节点。

---

## 2. 全量参数说明

### 2.1 `frames` — 坐标系与定位来源

| 参数名 | 类型 | 默认值 | 运行期可改 | 含义与调参说明 |
| --- | --- | --- | --- | --- |
| `frames.planning` | `string` | `"map"` | 只读 | 规划、局部地图与输出轨迹的固定参考坐标系；仅跑 FASTLIO2 无 PGO 时设为 `"lidar"`。 |
| `frames.robot` | `string` | `"body"` | 只读 | 机器人本体坐标系，节点查询 `frames.planning -> frames.robot` 的 TF 作为当前位姿。 |
| `frames.use_tf_pose` | `bool` | `true` | 只读 | `true` 时持续从 TF 读取位姿；`false` 时等待 RViz `/initialpose`。收到 `/initialpose` 后运行期会临时切为手动位姿。 |

### 2.2 `inputs` — 输入模式与话题

| 参数名 | 类型 | 默认值 | 运行期可改 | 含义与调参说明 |
| --- | --- | --- | --- | --- |
| `inputs.use_global_path` | `bool` | `false` | 只读 | `true` 订阅 `inputs.global_path_topic`；`false` 通过 RViz `/clicked_point` 逐点构建参考路径（`nav.launch.py` 中覆盖为 `true`）。 |
| `inputs.global_path_topic` | `string` | `"/pct_path"` | 只读 | 全局参考路径话题（`nav_msgs/Path`），要求 `header.frame_id == frames.planning`。 |
| `inputs.use_obstacle_cloud` | `bool` | `true` | 只读 | `true` 订阅实时障碍物点云；`false` 由 RViz `/goal_pose` 手点添加障碍物点。 |
| `inputs.obstacle_cloud_topic` | `string` | `"/fastlio2/world_cloud"` | 只读 | 障碍物点云话题（`sensor_msgs/PointCloud2`），与 `frames.planning` 不同帧时自动通过 TF 变换。 |

### 2.3 `obstacle` — 点云高度过滤与二维投影

| 参数名 | 类型 | 默认值 | 合法范围 | 运行期可改 | 含义与调参说明 |
| --- | --- | --- | --- | --- | --- |
| `obstacle.min_z` | `double` (m) | `0.2` | `< max_z` | 动态生效 | 保留障碍物点的最小高度，用于过滤地面点云；地面起伏或坡道误检时可适当调高（如 `0.25~0.3`）。 |
| `obstacle.max_z` | `double` (m) | `1.2` | `> min_z` | 动态生效 | 保留障碍物点的最大高度，过滤天花板、门框上方或高处杂点（Go2 机身高度约 0.4 m，留出雷达高度余量）。 |
| `obstacle.cloud_resolution` | `double` (m) | `0.1` | `> 0` | 动态生效 | 输入点云在 XY 平面的栅格降采样边长。越小保留细节越多但计算量上升；通常与 `map.resolution` 一致。 |

### 2.4 `map` — 局部体素地图与双圆柱碰撞模型

| 参数名 | 类型 | 默认值 | 合法范围 | 运行期可改 | 含义与调参说明 |
| --- | --- | --- | --- | --- | --- |
| `map.resolution` | `double` (m) | `0.1` | `> 0` | 动态生效 | 局部体素地图的体素边长。过小会显著增加膨胀体素数与内存占用；过大会丢失窄通道细节。 |
| `map.x_size` | `double` (m) | `50.0` | `> 0` | 动态生效 | 以机器人当前位置为中心的局部地图 X 方向总长度。 |
| `map.y_size` | `double` (m) | `50.0` | `> 0` | 动态生效 | 以机器人当前位置为中心的局部地图 Y 方向总宽度。 |
| `map.z_size` | `double` (m) | `5.0` | `> 0` | 动态生效 | 局部地图 Z 方向总高度。 |
| `map.ground_height` | `double` (m) | `0.0` | 有限实数 | 动态生效 | 局部地图 Z 方向下边界基准高度。 |
| `map.inflate_radius` | `double` (m) | `0.4` | `>= 0` | 动态生效 | 障碍物 XY 平面圆柱膨胀半径。Go2 半宽约 `0.35 m`；过窄通道卡住时可微调至 `0.32~0.35`，空旷避障求稳可增大到 `0.45~0.5`。 |
| `map.inflation_z_up` | `double` (m) | `0.4` | `>= 0` | 动态生效 | 障碍物体素向上膨胀的高度范围。 |
| `map.inflation_z_down` | `double` (m) | `0.2` | `>= 0` | 动态生效 | 障碍物体素向下膨胀的高度范围。 |
| `map.double_cylinder_offset` | `double` (m) | `0.35` | `>= 0` | 动态生效 | 沿轨迹切向（航向）前后双圆柱碰撞查询的中心偏移。Go2 机身前后较长时用双圆柱贴合机身包络；设为 `0.0` 退化为单圆柱中心检测。 |

### 2.5 `planner` — 局部规划调度与 B 样条约束

| 参数名 | 类型 | 默认值 | 合法范围 | 运行期可改 | 含义与调参说明 |
| --- | --- | --- | --- | --- | --- |
| `planner.replan_period` | `double` (s) | `0.5` | `>= 0` | 动态生效 | 两次重规划之间的最小时间间隔。越小对动态/新发现障碍物响应越快，但 CPU 占用更高且轨迹切换更频繁。 |
| `planner.local_path_horizon` | `double` (m) | `10.0` | `>= 0` | 动态生效 | 每次局部规划从全局参考路径向前截取的弧长。`0.0` 表示不截取整条路径；过长会导致 B 样条控制点过多、优化变慢。 |
| `planner.max_vel` | `double` (m/s) | `1.0` | `> 0` | 动态生效 | B 样条初始时间分配、可行性检查与优化器惩罚共用的最大速度上限。 |
| `planner.max_acc` | `double` (m/s^2) | `1.5` | `> 0` | 动态生效 | B 样条初始时间分配、可行性检查与优化器惩罚共用的最大加速度上限。 |
| `planner.ctrl_pt_dist` | `double` (m) | `0.2` | `> 0` | 动态生效 | 相邻 B 样条控制点之间的期望空间间距，直接决定控制点数量与轨迹分辨率。 |
| `planner.feasibility_tolerance` | `double` | `0.05` | `>= 0` | 动态生效 | 可行性检查时允许超出 `max_vel` / `max_acc` 的比例容差（如 `0.05` 表示允许超限 5%）。 |

### 2.6 `optimizer` — B 样条 L-BFGS 优化权重与安全裕度

| 参数名 | 类型 | 默认值 | 合法范围 | 运行期可改 | 含义与调参说明 |
| --- | --- | --- | --- | --- | --- |
| `optimizer.lambda_smooth` | `double` | `1.0` | `>= 0` | 动态生效 | 轨迹平滑项（三阶 jerk 平方）权重。增大可抑制控制点抖动，但过大可能减弱避障绕行幅度。 |
| `optimizer.lambda_collision` | `double` | `1000.0` | `>= 0` | 动态生效 | 碰撞反弹距离惩罚权重。增大可更强力推离障碍物，但过大可能引起轨迹剧烈弯折或优化振荡。 |
| `optimizer.lambda_feasibility` | `double` | `0.1` | `>= 0` | 动态生效 | 速度/加速度超限惩罚权重。 |
| `optimizer.lambda_fitness` | `double` | `1.0` | `>= 0` | 动态生效 | 时间重分配（refine）阶段对参考轨迹的贴合权重。若 refine 后轨迹擦碰障碍物，日志会提示适当增大或配合调大碰撞权重。 |
| `optimizer.dist0` | `double` (m) | `1.0` | `> 0` | 动态生效 | 碰撞反弹期望安全距离裕度：控制点到障碍物基准面距离小于 `dist0` 时产生排斥梯度。 |

### 2.7 `tracker` — 局部轨迹纯追踪与速度指令输出

| 参数名 | 类型 | 默认值 | 合法范围 | 运行期可改 | 含义与调参说明 |
| --- | --- | --- | --- | --- | --- |
| `tracker.publish_cmd_vel` | `bool` | `false` | 只读 | 是否启用局部轨迹跟踪并发布 `Twist`（`nav.launch.py` 中覆盖为 `true`）。 |
| `tracker.cmd_vel_topic` | `string` | `"/cmd_vel"` | 只读 | 速度指令输出话题。 |
| `tracker.cmd_vel_rate` | `double` (Hz) | `20.0` | `> 0` | 只读 | 跟踪控制定时器频率。 |
| `tracker.lookahead_distance` | `double` (m) | `0.6` | `> 0` | 动态生效 | 纯追踪沿轨迹向前搜索的前视弧长。越大走线越平顺但内切弯道；越小贴合轨迹越紧但容易左右摆头。 |
| `tracker.goal_tolerance` | `double` (m) | `0.35` | `> 0` | 动态生效 | 距全局终点小于该距离时判定到达并停车输出零速。 |
| `tracker.max_linear_vel` | `double` (m/s) | `0.6` | `> 0` | 动态生效 | 下发给机器人的最大前进线速度上限。 |
| `tracker.max_angular_vel` | `double` (rad/s) | `1.0` | `> 0` | 动态生效 | 下发给机器人的最大转向角速度上限。 |
| `tracker.angular_gain` | `double` | `1.5` | `> 0` | 动态生效 | 航向误差到角速度的比例增益 `omega = clamp(angular_gain * yaw_error, ±max_angular_vel)`。 |
| `tracker.heading_tolerance` | `double` (rad) | `0.8` | `(0, pi)` | 动态生效 | 允许边走边转的最大航向误差；误差超出时线速度置零，先原地转向对准轨迹。 |
| `tracker.slow_down_distance` | `double` (m) | `1.0` | `>= 0` | 动态生效 | 距全局终点小于该距离时线性降速（最低降至 `0.2 * max_linear_vel`），`0.0` 表示不额外减速。 |

---

## 3. 常见调参场景速查

- **窄门 / 窄走廊穿行困难**：优先调小 `map.inflate_radius`（如 `0.35`）与 `map.double_cylinder_offset`（如 `0.25`），必要时同步微调 `optimizer.dist0`（如 `0.6~0.8`）。
- **绕障动作太猛或轨迹抖动**：调大 `optimizer.lambda_smooth`（如 `2.0~5.0`），或适当减小 `optimizer.lambda_collision`。
- **实际行走速度偏慢或过弯停顿多**：提高 `tracker.max_linear_vel`、`tracker.heading_tolerance`（如 `1.0`），并配合增大 `tracker.lookahead_distance`（如 `0.8`）。
- **地面起伏误检成障碍物**：调高 `obstacle.min_z`（如 `0.25~0.3`）。
