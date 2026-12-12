# Go2 / Go2w Simulation & SLAM Workspace

面向 **Unitree Go2**（足式）与 **Unitree Go2w**（轮足式）的 ROS 2 仿真与 SLAM 建图工作空间。当前基于 Gazebo Classic 11 与 Livox Mid-360 仿真插件，集成 FASTLIO2（前端 LIO）与 PGO（GTSAM 位姿图回环），并通过 `bringup` 包统一管理机型、场景与算法切换。Go2 的运动控制已从 CHAMP 步态切换为 `rl_quadruped_controller` 强化学习策略；Go2w 保持原 CHAMP 链路。

## 目录结构

| 路径 | 说明 |
| --- | --- |
| `build.sh` | 统一编译脚本（自动加载 ROS 2 Humble 与 GTSAM 4.3 / Sophus / LibTorch / ONNX Runtime 路径） |
| `3rdparty/` | 统一第三方库目录（GTSAM 4.1.1、OSQP、pybind11、LibTorch、ONNX Runtime；不入库，版本与地址见 [`3rdparty/README.md`](3rdparty/README.md)） |
| `src/bringup/` | 统一启动入口（`sim_mapping.launch.py`、`sim.launch.py`、`slam.launch.py`、`nav.launch.py`）、URDF 组合、配置与 Gazebo 场景 |
| `src/control/` | `control_input_msgs`、`controller_common` 与 `rl_quadruped_controller`（Go2 RL 控制器） |
| `src/sim/go2_gazebo_hardware/` | Go2 的 Gazebo Classic `ros2_control` 硬件插件（关节 PD、IMU、足端接触力） |
| `src/sim/unitree-ros2/` | Go2 / Go2w 模型描述、CHAMP 步态控制与 `go2w_control` |
| `src/sim/mid360_simulation/` | Livox Mid-360 Gazebo 仿真插件（发布 `/livox/lidar` 与 `/livox/imu`） |
| `src/slam/FASTLIO2_ROS2/` | `fastlio2`、`pgo`、`localizer`、`hba` 与服务接口 |
| `src/driver/livox_ros_driver2/` | Livox `CustomMsg` / `CustomPoint` 消息定义与驱动 |
| `src/nav/pct_planner/` | 全局路径规划：PCT（点云层析）规划器、tomogram 生成与 RViz2 交互式选点 |

## 环境依赖

- **系统与框架**：Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11
- **Python 依赖**：由根目录 `.venv` 提供，使用 [uv](https://docs.astral.sh/uv/) 管理（`pyproject.toml` / `uv.lock`）。首次执行 `./build.sh` 会自动 `uv sync`；手动同步可用 `uv sync`，随后 `source .venv/bin/activate`。
- **第三方 C++ 库**（版本与下载地址见 [`3rdparty/README.md`](3rdparty/README.md)）：
  - **GTSAM 4.1.1 + OSQP 0.6.2 + pybind11 3.0.2**（`pct_planner` 依赖，源码放在 `3rdparty/`，首次编译时自动构建）
  - **LibTorch 2.5.0 CPU C++11 ABI**（`3rdparty/libtorch`）
  - **ONNX Runtime 1.23.2 C++**（`3rdparty/onnxruntime`）
  - **GTSAM 4.3.2**（`pgo` 依赖，默认路径 `/home/ww/program/3rdparty/gtsam/install`，尚未纳入 `3rdparty/`）
  - **Sophus 1.22.10**（默认路径 `/home/ww/program/3rdparty/Sophus/install`，尚未纳入 `3rdparty/`）
- **ROS 2 依赖**：`gazebo_ros`、`gazebo_ros2_control`、`controller_manager`、`rviz2`、`xacro`、`python3-tk` 等，可通过 `rosdep` 安装：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

首次编译前准备推理运行时：

```bash
cd 3rdparty
curl -LO 'https://download.pytorch.org/libtorch/cpu/libtorch-cxx11-abi-shared-with-deps-2.5.0%2Bcpu.zip'
unzip libtorch-cxx11-abi-shared-with-deps-2.5.0%2Bcpu.zip
curl -LO 'https://github.com/microsoft/onnxruntime/releases/download/v1.23.2/onnxruntime-linux-x64-1.23.2.tgz'
tar xzf onnxruntime-linux-x64-1.23.2.tgz && mv onnxruntime-linux-x64-1.23.2 onnxruntime
```

> 若本地 GTSAM 4.3 / Sophus 安装在其他路径，请同步修改 [`build.sh`](build.sh) 中的路径配置，并在启动 `pgo` 时通过 `gtsam_lib_dir:=<path>` 指定动态库目录。

## 编译

在工作空间根目录执行：

```bash
# 全量编译
./build.sh

# 指定包构建 / 限制并发
./build.sh --packages-select bringup mid360_simulation
./build.sh --executor sequential
```

## Quick Start

### 1. 加载环境

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### 2. 启动仿真 + 建图

默认启动 **Go2 + 室内默认场景（`indoor/indoor.world`）+ FASTLIO2（`lio`）+ Gazebo GUI + RViz**：

```bash
ros2 launch bringup sim_mapping.launch.py
```

Go2 默认在物理恢复后自动完成 `fixed down -> fixed stand -> RL` 起立序列（约 5.6 s），
出现 `Simulation ready` 后即可发送速度指令。需要手动控制模式时使用
`rl_autostart:=false`。

### 3. 常用启动参数

| 参数 | 可选值 / 说明 | 默认值 |
| --- | --- | --- |
| `model` | 机器人模型：`go2`、`go2w` | `go2` |
| `mapping_mode` | 建图算法模式：`lio`（纯 FASTLIO2）、`pgo`（FASTLIO2 + GTSAM 位姿图优化） | `lio` |
| `world` | Gazebo `.world` 文件路径 | `bringup/worlds/indoor/indoor.world` |
| `lio_config` | FASTLIO2 YAML 配置路径 | `bringup/config/lio_sim.yaml` |
| `pgo_config` | PGO YAML 配置路径（空则使用 `pgo/config/pgo.yaml`） | `""` |
| `rl_autostart` | Go2 是否自动起立并进入 RL（`true`/`false`） | `true` |


### 4. 常用运行示例

**切换内置 Gazebo 地图：**

可用场景位于 `src/bringup/worlds/`（详见 [`src/bringup/worlds/README.md`](src/bringup/worlds/README.md)），常用`office/service.world`

```bash
worlds=$(ros2 pkg prefix --share bringup)/worlds
ros2 launch bringup sim_mapping.launch.py world:="$worlds/office/service.world"
```

**分开启动仿真与 SLAM：**

```bash
# 终端 1：启动仿真，等待输出 "Simulation ready"
ros2 launch bringup sim.launch.py model:=go2

# 终端 2（同 ROS_DOMAIN_ID）：启动 SLAM
ros2 launch bringup slam.launch.py mapping_mode:=lio
```

### 5. 控制机器人移动

- **Go2（RL）**：`/cmd_vel` 由 `bringup/control_input_adapter` 转成
  `control_input_msgs/Inputs` 后送入 `rl_quadruped_controller`，可直接使用
  `teleop_twist_keyboard` 等常规速度源。
- **Go2 模式切换**：手动模式使用 `/go2/control_mode`
  （`1` passive、`2` fixed down/stand、`3` RL），例如：

  ```bash
  ros2 topic pub -r 20 -t 20 /go2/control_mode std_msgs/msg/Int32 '{data: 2}'
  # 约 2 s 后再次发送 2 进入 fixed stand，再发送 3 进入 RL
  ```

- **Go2w**：开启 `gui:=true` 时会自动弹出 `go2w_control` 高层控制窗口，也可直接向其对应 ROS 话题发送控制指令；仍由 CHAMP 步态控制。


### 6. 保存 3D 地图

保存 3D 点云地图需在启动时启用 PGO（`mapping_mode:=pgo`），建图完成后确保目标目录已存在，再调用 `/pgo/save_maps` 服务：

```bash
map_dir=$(mktemp -d "data/maps/office_pgo_$(date +%Y%m%d_%H%M%S)_XXXXXX")
ros2 service call /pgo/save_maps interface/srv/SaveMaps   "{file_path: '$map_dir', save_patches: true}"
```

- 保存目录下会生成合并后的全局点云 `map.pcd`。
- `save_patches: true` 时会额外保存关键帧点云 `patches/*.pcd` 与位姿文件 `poses.txt`（供后续 `hba` 离线地图优化使用）；仅需导出整张地图时可设为 `false`。
- 查看地图 `pcl_viewer "$map_dir/map.pcd" `

### 7. 全局路径规划（PCT Planner）

`pct_planner` 基于点云层析（tomogram）做多楼层全局规划，直接使用上一步导出的 `map.pcd`：

```bash
./build.sh --packages-select pct_planner   # 首次会编译 3rdparty 中的 GTSAM 4.1.1 / OSQP（约 5–10 分钟）
source install/setup.bash
ros2 launch pct_planner pct_planner.launch.py    # 默认取 data/maps 下最新的 map.pcd
```

- 该 launch **只启动规划节点**（不启动 RViz）；可视化由导航栈 `nav.launch.py` 负责，独立调试时可自行 `rviz2 -d`。
- tomogram 首次运行时由 GPU 生成并缓存到 `data/tomogram/<建图目录名>_<pcd 名>.pickle`；修改 `src/nav/pct_planner/tomography/config/scene_go2.py` 后需加 `regen_tomo:=true`。
- 参数与场景说明见 [`src/nav/pct_planner/README.md`](src/nav/pct_planner/README.md)。

### 8. 导航栈（与仿真配合）

`nav.launch.py` 启动导航侧完整链路：**FASTLIO2 前端 + 重定位（ICP）+ PCT 全局规划器 + RViz**。与只启动仿真的 `sim.launch.py` 分两个终端配合，**仿真侧需关闭 RViz**，否则会打开两个窗口：

```bash
# 终端 A：只启动仿真
ros2 launch bringup sim.launch.py rviz:=false

# 终端 B：导航栈（默认取 data/maps 下最新建图目录）
ros2 launch bringup nav.launch.py
```

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `map_dir` | 最新 `data/maps/*` | PGO 建图目录（含 `map.pcd`），同时用于重定位与 tomogram |
| `tomogram` | 空（按地图名生成） | tomogram 缓存路径 |
| `scene` | `Go2` | tomography 场景参数 |
| `frame_id` | `map` | 点云与路径坐标系 |
| `regen_tomo` | `false` | 修改场景参数后重新生成 tomogram |
| `lio_config` | `bringup/config/lio_sim.yaml` | FASTLIO2 配置 |
| `relocalize` | `true` | 是否用下方初始位姿触发一次重定位 |
| `x` / `y` / `z` / `yaw` | `0.0` | 重定位初始位姿（map 帧下的机体位姿） |
| `rviz` | `true` | 是否启动 RViz（`bringup/config/nav.rviz`） |
| `use_sim_time` | `true` | 与仿真配套；离线规划可置 `false` |

初始位姿是 **map 帧下的机体位姿**，`map` 原点为建图起点：导航时的仿真出生点与建图时一致则保持默认 `0`；若出生点相对建图起点偏移 `(dx, dy, dyaw)`，传入对应值：

```bash
ros2 launch bringup nav.launch.py x:=-1.5 y:=-1.5 yaw:=0.0
```

TF 链路由 `localizer`（`map -> lidar`）与 `fastlio2`（`lidar -> body`）共同提供；重定位成功后 `/localizer/relocalize_check`（`code: 0`）返回 `valid: true`，RViz 固定帧 `map` 即可显示机器人与规划结果。需要重新定位时可直接调用 `/localizer/relocalize`（`pcd_path` + `x/y/z/yaw/pitch/roll`）。RViz 中选择 **Publish Point**，**点一次目标点**即可规划出从机器狗当前位姿（TF `map -> body`）到目标的路径，发布在 `/pct_path`。

> 与 `sim.launch.py` 的默认出生点（`world_init_x/y` 均为 1.5 m、`z` 自动取站立高度）对应：只要建图与导航都用默认出生点，初始位姿保持全 `0` 即可。

## 测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -m pytest -q src/bringup/test/test_sim_mapping_launch.py
colcon test --packages-select bringup fastlio2 mid360_simulation go2w_description go2w_config
colcon test-result --verbose
```

策略契约检查（不启动 ROS 节点、仿真或电机）：

```bash
ros2 run rl_quadruped_controller onnx_policy_contract_check \
  "$(ros2 pkg prefix --share go2_description)/config/moe_cts_77k"
```

预期输出：`PASS: ONNX Runtime float32 [1,450] -> [1,12], 200/4=50 Hz contract`。
