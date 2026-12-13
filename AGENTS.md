# AGENTS.md

> 本文档位于项目根目录，由**用户与 Agent 共同维护**，作为本仓库的长期工程契约与协作上下文。
> 原则：保持精炼、准确，只记录已确认的事实与稳定约束；当架构分层、关键接口、构建测试方式或核心约定发生变化时，应同步更新本文档。

---

## 1. 项目定位与阶段目标

- **目标**：完成 **Unitree Go2**（足式）与 **Unitree Go2w**（轮足式）的建图（SLAM）与导航系统开发，支持多种算法方案的横向对比与验证，覆盖**仿真验证**与**真机部署**两条链路。
- **当前阶段**：聚焦**仿真阶段**（Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic 11），已打通 Go2 强化学习运动控制与 Go2w/CHAMP 仿真链路，优先完成 Go2 / Go2w 仿真与建图闭环，随后逐步扩展多套 SLAM、定位与导航算法，并保持算法层与平台解耦以平滑迁移真机。

---

## 2. 核心工程契约

### 2.1 架构分层（单一职责）

每一层只承担单一职责，依赖关系单向清晰，禁止跨层耦合与反向渗透：

1. **平台适配层（仿真 / 驱动）** — `src/sim/`、`src/driver/`
   - 负责机器人模型、运动控制、传感器仿真插件或真机硬件驱动。
   - 对外暴露标准 ROS 2 接口（Topic / Service / Action / TF），不感知上层具体使用哪种 SLAM 或导航算法。
2. **运动控制层（RL 步态）** — `src/control/`
   - `rl_quadruped_controller` 负责策略推理、FSM 与关节 PD 命令；`controller_common` / `control_input_msgs` 提供公共状态与输入消息。
   - 只依赖 `ros2_control` 关节/IMU/传感器接口和标准速度、模式输入，不硬编码 Gazebo、特定机型驱动或导航实现。
3. **算法层（SLAM / 定位 / 导航）** — `src/slam/`（及后续 `src/nav/` 等）
   - 负责建图、状态估计、重定位、路径规划与运动决策等核心算法。
   - 只依赖标准传感器与里程计接口，不硬编码特定仿真器、特定机型或真机驱动内部细节。
4. **系统集成层（编排与配置）** — `src/bringup/`
   - 负责统一启动入口、机型切换（`go2` / `go2w`）、运行环境切换（仿真 / 真机）、算法方案切换、参数装配、话题重映射与场景资源管理。
   - 仿真与真机差异（如 `use_sim_time`、IMU 单位尺度、外参、话题名）统一收敛在适配层与 `bringup` 配置边界，不侵入算法核心。

### 2.2 模块解耦（面向接口）

- 各模块之间通过明确的 **ROS 2 接口、TF 语义、Launch 参数和配置文件契约**协作，不依赖其他模块的内部实现。
- 同一能力的不同算法方案（如不同 LIO/SLAM/PGO/Nav2 方案）应对齐输入输出接口边界，使方案切换与对比只需在 `bringup` 层调整启动分支或配置。
- 上游/第三方基础包（`unitree-ros2`、`FASTLIO2_ROS2`、`livox_ros_driver2`、`mid360_simulation`）尽量保持原结构整洁：优先在 `bringup` 中做封装、配置与组合；确需修改上游包时，仅做最小必要的接口修正，不顺带重构无关代码。

### 2.3 代码风格与健壮性策略

- **简约与高可维护性**：以最小清晰实现完成目标，避免过度抽象、无谓封装层和重复逻辑。
- **边界校验（Fail Fast）**：在模块对外接口处做适当且明确的校验——包括 Launch 参数、YAML 配置加载、ROS 回调输入、消息有效性、外部文件/模型路径等；遇到非法输入或缺失资源时直接报错或按契约显式处理，不静默兜底、不伪造数据。
- **内部不做防御型编程**：通过边界校验后的内部逻辑和私有函数默认前置条件成立，不做冗余判空、重复参数检查、层层 `try/catch` 或掩盖问题的默认值回退。

---

## 3. 工作空间结构与现状

| 路径 | 层级 / 职责 | 说明 |
| --- | --- | --- |
| `build.sh` | 构建入口 | 加载 ROS 2 Humble，注入本地 GTSAM 4.3 / Sophus / LibTorch / ONNX Runtime 路径并执行 `colcon build --symlink-install` |
| `3rdparty/` | 统一第三方库目录 | `gtsam-4.1.1`、`osqp`（0.6.2）、`pybind11`（3.0.2）、`libtorch`（2.5.0 CPU C++11 ABI）、`onnxruntime`（1.23.2）；源码与产物不入库，版本与地址见 `3rdparty/README.md` |
| `src/bringup/` | 系统集成层 | `bringup` 包：统一 launch、配置、地图、RViz 与 Gazebo 世界资源（`worlds/` 含可用房间模型 |
| `src/control/` | 运动控制层 | `control_input_msgs`、`controller_common`、`rl_quadruped_controller`（ONNX/TorchScript 策略与 FSM） |
| `src/driver/livox_ros_driver2/` | 驱动与消息层 | Livox 真机驱动及 `CustomMsg` / `CustomPoint` 消息定义 |
| `src/sim/go2_gazebo_hardware/` | 仿真平台层 | Go2 的 Gazebo Classic `ros2_control` 硬件插件：关节 PD、IMU、足端接触力 |
| `src/sim/mid360_simulation/` | 仿真传感层 | Livox Mid-360 Gazebo 射线仿真插件与 `mid360.xacro` 宏 |
| `src/sim/unitree-ros2/` | 仿真平台层 | `champ`（Go2w 步态控制）、`champ_teleop`、`go2w_control`、`go2_description` / `go2w_description`、`go2_config` / `go2w_config` |
| `src/slam/FASTLIO2_ROS2/` | SLAM 算法层 | `fastlio2`（前端 LIO）、`pgo`（GTSAM 位姿图回环）、`localizer`（重定位）、`hba`（离线优化）、`interface`（服务接口） |
| `src/nav/pct_planner/` | 规划算法层 | `pct_planner`：点云层析（tomogram）全局规划；`launch/pct_planner.launch.py` 只启动规划节点，导航栈由 `bringup` 的 `nav.launch.py` 组合 |
| `src/nav/scan_planner/` | 规划算法层 | `scan_planner`：SCAN-Planner B 样条轨迹优化 + A* 局部规划；接收全局路径（`/pct_path`）与 TF 位姿、SLAM 世界点云障碍物，输出 `/plan` 与 `/cmd_vel`（见 `docs/devel/2026-12-12-scan-planner适配.md`） |

---

## 4. 关键接口与已知约束

- **双机型差异（Go2 vs Go2w）**
  - Go2 机身根坐标系为 `base_link`（含 `trunk`），Go2w 为 `base`（含 `body`）；两者的控制器集合、控制入口和仿真出生高度不同，切换机型须成套切换描述、坐标系与控制配置。
  - Go2 使用 RL 链路：`go2_gazebo_hardware/Go2GazeboSystem` + `joint_state_broadcaster` + `rl_quadruped_controller`（`moe_cts_77k` ONNX 策略），不启动 CHAMP；Go2w 保持 CHAMP + `joint_group_effort_controller` / `joint_group_velocity_controller` 原链路。
  - Go2 / Go2w 裸描述不依赖 Mid-360；`bringup/urdf/` 中的 `go2_mid360.urdf.xacro`、`go2w_mid360.urdf.xacro` 分别组合机型和雷达宏，挂载不添加质量或碰撞体。
- **Go2 RL 控制接口**
  - 硬件插件导出 12 关节 `position/velocity/effort/kp/kd` 命令与 `position/velocity/effort` 状态，以及 `imu_sensor`、`foot_force` 传感器状态；`write()` 内按 `tau = tau_ff + kp(q_des - q) + kd(dq_des - dq)` 计算力矩并限幅。
  - 控制器配置固定在 `go2_description/config/ros_control/rl_controller.yaml`；`controller_manager.update_rate` 必须与控制器 `update_rate` 同为 200 Hz，配合 `decimation: 4` 保持 50 Hz 推理契约。
  - 策略输入为 `control_input_msgs/Inputs`：`/cmd_vel` 与 `/go2/control_mode` 由 `bringup/control_input_adapter` 转换；`1` passive、`2` fixed down/stand、`3` RL。仿真默认 `rl_autostart:=true` 自动执行 `2 -> 2 -> 3` 起立序列。
  - `robot_description_topic` 默认 `/robot_description`；`go2_description` 必须保留 `moe_cts_77k/{config.yaml,policy.onnx}`。
  - `gazebo_ros2_control` 会把 URDF 作为单条 `--param robot_description:=...` 规则注入 `rcl`；URDF 文本中禁止出现英文逗号 `,` 或冒号加空格 `: `，否则 `rcl_parse_arguments` 失败。`test_sim_mapping_launch.py` 对此有回归断言。
- **传感器与 SLAM 接口注意点**
  - 上层 Xacro 的 Mid-360 频率为 Go2 10 Hz、Go2w 10 Hz；两者均为每帧 20000 个射线采样、降采样因子 5、最大量程 30 m、测距高斯噪声标准差 0.01 m。
  - Mid-360 仿真发布 `/livox/lidar`（`livox_ros_driver2/msg/CustomMsg`，不发布 `PointCloud2`）和 `/livox/imu`（`sensor_msgs/msg/Imu`）。点云使用仿真快照时间，各点的 `offset_time` 为 0。`bringup` 的 SLAM 入口向 FASTLIO2 传入 `imu_acc_scale=1.0`（m/s²），FASTLIO2 原入口仍默认 10。
  - Mid-360 雷达与内置 IMU 外参：URDF 中 `livox -> livox_imu` 平移为 `[0.011, 0.02329, -0.04412]`，对应 FASTLIO2 配置的 `t_il` 为反向 `[-0.011, -0.02329, 0.04412]`，`r_il` 为单位阵。
- **TF 边界**
  - 严格遵守单发布者原则：同一 child frame 不能由 CHAMP 里程计链与 SLAM 估计链同时发布。统一启动中 SLAM 使用 `[map ->] lidar -> body`；Go2w 封装将物理机身、原装雷达的 TF 改为 `go2w_body`、`go2w_lidar`（旧入口保持原帧名）。
  - Go2 RL 独立仿真由 `gazebo_ros_p3d` 的 `/odom/ground_truth` 经 `bringup/ground_truth_tf` 发布 `odom -> base_link`；该树与 SLAM 的 `lidar -> body` 树互不连接，建图时不要重复发布 `map`/`odom` 链路。

---

## 5. 构建、测试与运行

### 构建

始终通过根目录脚本编译（脚本已配置 `-DROS_EDITION=ROS2 -DDISTRO_ROS=humble`、编译数据库及第三方库路径），支持透传 `colcon build` 参数：

```bash
# 全量构建
./build.sh

# 指定包构建
./build.sh --packages-select bringup mid360_simulation
```

> **第三方动态库注意**：本机 GTSAM 4.3 安装于 `/home/ww/program/3rdparty/gtsam/install`（Sophus 位于 `/home/ww/program/3rdparty/Sophus/install`）。运行依赖 GTSAM 的节点（如 `pgo`）前，需确保 `/home/ww/program/3rdparty/gtsam/install/lib` 位于 `LD_LIBRARY_PATH` 前列，避免误加载系统 `/usr/local/lib` 中的旧版库。
>
> **RL 推理运行时**：`3rdparty/libtorch`（2.5.0 CPU C++11 ABI）与 `3rdparty/onnxruntime`（1.23.2）由 `build.sh` 注入 `Torch_DIR`、`ONNXRUNTIME_ROOT`、`CMAKE_PREFIX_PATH` 与 `LD_LIBRARY_PATH`；RL 控制器与检查程序带工作空间内 RPATH。缺失时先按 README 下载，再编译 `rl_quadruped_controller`。
>
> **Python 虚拟环境**：根目录 `.venv` 由 uv 管理（依赖声明 `pyproject.toml`、锁定 `uv.lock`），提供 `pct_planner` 所需的 CuPy / Open3D / NumPy。`build.sh` 在 `.venv` 缺失时自动 `uv sync`；`pct_planner` 的 CMake 直接引用该解释器，构建时无需激活环境。`pct_planner` 使用 `3rdparty/` 中的 GTSAM 4.1.1 + OSQP（首次编译约 5–10 分钟），与工作空间 GTSAM 4.3 进程内隔离。
>
> **第三方库契约**：新增或升级第三方库统一放到 `3rdparty/`，并在 `3rdparty/README.md` 记录版本、项目地址与放置路径；该目录除 README 外均不入库，不提供下载脚本。

### 快速开始

```bash
# 加载工作空间环境
source /opt/ros/humble/setup.bash
source install/setup.bash

# 指定模型 Go2 + 指定世界 office + 指定slam算法 PGO
ros2 launch bringup sim_mapping.launch.py world:=src/bringup/worlds/office/service.world mapping_mode:=pgo model:=go2

# 也可在终端 A 只启动仿真，等待出现 Simulation ready 提示：
ros2 launch bringup sim.launch.py gui:=false rviz:=false
# 在同一 ROS_DOMAIN_ID 下，从终端 B 单独启动 SLAM：
ros2 launch bringup slam.launch.py

# 导航栈（FASTLIO2 + 重定位 + 全局规划 + RViz）与仿真配合：
ros2 launch bringup sim.launch.py rviz:=false   # 终端 A：仿真侧必须关 RViz
ros2 launch bringup nav.launch.py                # 终端 B：默认取 data/maps 下最新建图目录
ros2 launch bringup nav.launch.py x:=1.0 y:=0.5 yaw:=0.3   # 指定重定位初始位姿（map 帧）
```

- Go2 默认 `rl_autostart:=true`，在物理恢复后自动执行 `mode 2 -> 2 -> 3`，约 5.6 s 进入 RL 并站立；需要手动模式时传 `rl_autostart:=false`，再用 `/go2/control_mode` 切换。
- Go2 速度控制仍使用 `/cmd_vel`；`bringup/control_input_adapter` 负责转换为 `/control_input`。Go2w 仍由 `go2w_control` / CHAMP 链路控制。
- Gazebo 场景入口放在 `src/bringup/worlds/<场景名>/<文件>.world`，`bringup` 只导出 `${prefix}/worlds`；子目录中的模型用相对于该根的 `model://<场景名>/...` URI，避免同名模型串用。
- `sim.launch.py` 负责 Gazebo、机器人、控制器、传感器与 RViz；`slam.launch.py` 只负责 FASTLIO2 和可选 PGO。独立仿真默认显示机器人；组合入口使用 LIO/PGO 建图视图，显示 `/fastlio2/body_cloud` 与 `/fastlio2/world_cloud`。分开运行时可通过 `rviz_config:="$(ros2 pkg prefix --share fastlio2)/rviz/fastlio2.rviz"` 为仿真入口选择 LIO 点云视图。
- `nav.launch.py` 只负责导航侧（FASTLIO2 前端 + `localizer` 重定位 + PCT 全局规划器 + SCAN-Planner 局部规划器 + `bringup/config/nav.rviz`），不启动仿真也不反向 Include `sim.launch.py`；与仿真配合时仿真侧必须传 `rviz:=false`，否则会出现两个 RViz。地图入口为 `map_dir`（默认 `data/maps` 下最新目录），同时供重定位与 tomogram 使用；`x/y/z/yaw` 为 map 帧下的重定位初始位姿（map 原点即建图起点，出生点与建图一致时全取 0），由 `bringup/scripts/relocalize_once` 调用 `/localizer/relocalize`。TF 链：`localizer` 发布 `map -> lidar`，`fastlio2` 发布 `lidar -> body`。
- `nav.launch.py` 的局部规划仅适配 Go2（`local_planner:=true` 默认开启，`local_planner:=false` 只跑全局规划）：`scan_planner` 订阅 `/pct_path` 与 `/fastlio2/world_cloud`，以 `map -> body` 位姿做 B 样条局部优化，输出 `/plan` 与 `/cmd_vel`；`/cmd_vel` 由仿真侧的 `bringup/control_input_adapter` 转成 RL 控制器输入，需要 Go2 处于模式 3。
- `nav.launch.py` 默认将各导航节点（`lio_node`、`localizer_node`、`pct_planner_node`、`motion_plan`、`relocalize_once`，排除 `rviz2`）输出写入 `<workspace>/runlog/<YYYYMMDD_HHMMSS>/`（含单节点 `.log` 与带时间戳合并的 `all.log`）。可通过 `save_log:=false` 关闭写文件、`log_screen:=false` 静默终端节点打印（仅留启动摘要）或 `log_dir:=...` 指定目录；两者不可同时为 `false`。
- 仿真默认通过 `params_file` 向 Gazebo 传入 `champ_gazebo/config/gazebo.yaml`（`/clock` 发布频率配置为 200 Hz）。
- 仿真先在 Gazebo 暂停时配置控制器，恢复物理并确认 MID360 IMU 稳定后报告就绪；组合入口在此之后才启动建图。外部 world 需要使用 ODE 物理引擎。
- 涉及 Gazebo 的测试或仿真联调，应显式隔离 `ROS_DOMAIN_ID` 与 `GAZEBO_MASTER_URI`，并在结束后清理本次启动的仿真进程，不影响其他会话。
- `scan_planner` 随工作空间一起由 `./build.sh` 编译，无需独立工作空间；所有节点与核心算法参数集中于 `src/nav/scan_planner/config/scan_planner.yaml`（严格 Fail-Fast，数值参数支持运行期 `ros2 param get/set`，详见 `docs/devel/2026-12-13-scan-planner参数配置说明.md`）。仿真与 SLAM 运行后，`ros2 launch scan_planner scan_planner.launch.py` 按该 YAML 启动，可在其中或通过 `params_file:=...` 切换无 PGO（`frames.planning: lidar`）或纯 RViz 手点模式。

### 测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -m pytest -q src/bringup/test/test_sim_mapping_launch.py
ros2 run rl_quadruped_controller onnx_policy_contract_check \
  "$(ros2 pkg prefix --share go2_description)/config/moe_cts_77k"
```

策略契约检查不启动 ROS 节点、DDS、Gazebo 或电机，适合每次修改控制器或策略配置后先单独运行。

---

## 6. 协作与演进规范

- **设计先行**：新算法接入或复杂接口设计先在 `docs/devel/YYYY-MM-DD-<主题>.md` 中写明边界、接口契约与验证方案。
- **提交信息**：遵循 Conventional Commits 风格（如 `feat(slam): ...`、`fix(bringup): ...`、`docs: ...`）。
- **持续维护本文档**：
  - 用户与 Agent 均可提议或直接更新 `AGENTS.md`。
  - 新增顶层能力模块、调整构建依赖或沉淀新工程契约时，同步精简更新对应章节，删除过时表述。
