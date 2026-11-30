# Go2 / Go2w Simulation & SLAM Workspace

面向 **Unitree Go2**（足式）与 **Unitree Go2w**（轮足式）的 ROS 2 仿真与 SLAM 建图工作空间。当前基于 Gazebo Classic 11 与 Livox Mid-360 仿真插件，集成 FASTLIO2（前端 LIO）与 PGO（GTSAM 位姿图回环），并通过 `bringup` 包统一管理机型、场景与算法切换。

## 目录结构

| 路径 | 说明 |
| --- | --- |
| `build.sh` | 统一编译脚本（自动加载 ROS 2 Humble 与 GTSAM 4.3 / Sophus 路径） |
| `src/bringup/` | 统一启动入口（`sim_mapping.launch.py`、`sim.launch.py`、`slam.launch.py`）、URDF 组合、配置与 Gazebo 场景 |
| `src/sim/unitree-ros2/` | Go2 / Go2w 模型描述、CHAMP 步态控制与 `go2w_control` |
| `src/sim/mid360_simulation/` | Livox Mid-360 Gazebo 仿真插件（发布 `/livox/lidar` 与 `/livox/imu`） |
| `src/slam/FASTLIO2_ROS2/` | `fastlio2`、`pgo`、`localizer`、`hba` 与服务接口 |
| `src/driver/livox_ros_driver2/` | Livox `CustomMsg` / `CustomPoint` 消息定义与驱动 |

## 环境依赖

- **系统与框架**：Ubuntu 22.04、ROS 2 Humble、Gazebo Classic 11
- **第三方 C++ 库**：
  - **GTSAM 4.3**（`pgo` 依赖，默认路径 `/home/ww/program/3rdparty/gtsam/install`）
  - **Sophus**（默认路径 `/home/ww/program/3rdparty/Sophus/install`）
- **ROS 2 依赖**：`gazebo_ros`、`gazebo_ros2_control`、`controller_manager`、`rviz2`、`xacro`、`python3-tk` 等，可通过 `rosdep` 安装：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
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

### 3. 常用启动参数

| 参数 | 可选值 / 说明 | 默认值 |
| --- | --- | --- |
| `model` | 机器人模型：`go2`、`go2w` | `go2` |
| `mapping_mode` | 建图算法模式：`lio`（纯 FASTLIO2）、`pgo`（FASTLIO2 + GTSAM 位姿图优化） | `lio` |
| `world` | Gazebo `.world` 文件路径 | `bringup/worlds/indoor/indoor.world` |
| `lio_config` | FASTLIO2 YAML 配置路径 | `bringup/config/lio_sim.yaml` |
| `pgo_config` | PGO YAML 配置路径（空则使用 `pgo/config/pgo.yaml`） | `""` |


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

- **Go2 / 通用速度控制**：向 `/cmd_vel` 发送速度指令（例如 `ros2 run teleop_twist_keyboard teleop_twist_keyboard`）。
- **Go2w**：开启 `gui:=true` 时会自动弹出 `go2w_control` 高层控制窗口，也可直接向其对应 ROS 话题发送控制指令。


### 6. 保存 3D 地图

保存 3D 点云地图需在启动时启用 PGO（`mapping_mode:=pgo`），建图完成后确保目标目录已存在，再调用 `/pgo/save_maps` 服务：

```bash
map_dir=$(mktemp -d "src/bringup/maps/office_pgo_$(date +%Y%m%d_%H%M%S)_XXXXXX")
ros2 service call /pgo/save_maps interface/srv/SaveMaps   "{file_path: '$map_dir', save_patches: true}"
```

- 保存目录下会生成合并后的全局点云 `map.pcd`。
- `save_patches: true` 时会额外保存关键帧点云 `patches/*.pcd` 与位姿文件 `poses.txt`（供后续 `hba` 离线地图优化使用）；仅需导出整张地图时可设为 `false`。
- 查看地图 `pcl_viewer "$map_dir/map.pcd" `

## 测试

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon test --packages-select bringup fastlio2 mid360_simulation go2w_description go2w_config
colcon test-result --verbose
```
