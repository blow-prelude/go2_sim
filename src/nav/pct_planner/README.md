# PCT Planner

## Overview

This is an implementation of paper **Efficient Global Navigational Planning in 3-D Structures Based on Point Cloud Tomography** (accepted by TMECH).
It provides a highly efficient and extensible global navigation framework based on a tomographic understanding of the environment to navigate ground robots in multi-layer structures.

**Demonstrations**: [pct_planner](https://byangw.github.io/projects/tmech2024/)

![demo](rsc/docs/demo.png)

## Citing

If you use PCT Planner, please cite the following paper:

[Efficient Global Navigational Planning in 3-D Structures Based on Point Cloud Tomography](https://ieeexplore.ieee.org/document/10531813)

```bibtex
@ARTICLE{yang2024efficient,
  author={Yang, Bowen and Cheng, Jie and Xue, Bohuan and Jiao, Jianhao and Liu, Ming},
  journal={IEEE/ASME Transactions on Mechatronics},
  title={Efficient Global Navigational Planning in 3-D Structures Based on Point Cloud Tomography},
  year={2024},
  volume={},
  number={},
  pages={1-12}
}
```

## Prerequisites

### Environment

- Ubuntu 22.04
- **ROS2 Humble** (ros-humble-desktop-full) — see [ROS2 install guide](https://docs.ros.org/en/humble/Installation.html)
- CUDA 12.x (tested with 12.8)
- CMake >= 3.22, GCC >= 11, Eigen3

> **Note:** The original codebase targeted ROS1 Noetic. This fork has been fully ported to **ROS2 Humble** and tested on Ubuntu 22.04 + CUDA 12.8.

### Python

- Python >= 3.10
- [CuPy](https://docs.cupy.dev/en/stable/install.html) matching your CUDA version (e.g. `cupy-cuda12x`)
- Open3D
- NumPy >= 2.x, SciPy

```bash
pip install cupy-cuda12x open3d numpy scipy
```

## Build & Install

Inside the package, there are two modules: the point cloud tomography module for tomogram reconstruction (in **tomography/**) and the planner module for path planning and optimization (in **planner/**).

Build the planner module:

```bash
cd planner/
./build_thirdparty.sh   # builds GTSAM 4.1.1 and OSQP from source (~5–10 min)
./build.sh              # builds the pybind11 .so modules
```

> See **SETUP.md** for a full step-by-step guide including common pitfalls and compatibility notes.

## Run Examples — Original Scenes (ROS2)

Three example scenarios are provided: **"Spiral"**, **"Building"**, and **"Plaza"**.
- **"Spiral"**: A spiral overpass scenario released in the [3D2M planner](https://github.com/ZJU-FAST-Lab/3D2M-planner).
- **"Building"**: A multi-layer indoor scenario with various stairs, slopes, overhangs and obstacles.
- **"Plaza"**: A complex outdoor plaza for repeated trajectory generation evaluation.

### Tomogram Construction

- Unzip the pcd files in **rsc/pcd/pcd_files.zip** to **rsc/pcd/**.
- Run the standalone tomography script (no ROS required):

```bash
cd tomography/scripts/
python3 run_standalone.py --scene Building
```

The generated tomogram is saved to **rsc/tomogram/**.

### Trajectory Generation

```bash
cd planner/scripts/
python3 plan_standalone.py --scene Building
```

---

## Running on a Custom PCD — Clinic Scene (ROS2 Interactive)

This fork adds a fully interactive ROS2 workflow where you click start/end points in **RViz2** and the planned path is published live.

### 1. Place your PCD file

```bash
cp /path/to/clinic.pcd rsc/pcd/clinic.pcd
```

### 2. Run tomography (once, or when scene config changes)

```bash
cd tomography/scripts/
python3 run_standalone.py --scene Clinic
```

Output: `rsc/tomogram/clinic.pickle`

### 3. Launch the interactive node + RViz2

**Option A — two terminals:**

```bash
# Terminal 1: planner node
source /opt/ros/humble/setup.bash
python3 run_ros2_interactive.py --skip-tomo

# Terminal 2: RViz2
source /opt/ros/humble/setup.bash
rviz2 -d rsc/rviz/pct_ros2.rviz
```

**Option B — single launcher (RViz2 opens automatically):**

```bash
./launch_ros2.sh --skip-tomo
```

### 4. Pick start and end points in RViz2

1. Select the **"Publish Point"** tool from the toolbar.
2. **Click** a start location → green sphere appears.
3. **Click** an end location → red sphere appears and planning runs automatically.
4. The planned path appears as a green line on the `/pct_path` topic.

> The z coordinate of each click is used to automatically select the correct floor/slice. Click directly on the coloured tomogram layer for the floor you want.

### ROS2 Topics

| Topic | Type | Content |
|-------|------|---------|
| `/global_points` | `sensor_msgs/PointCloud2` | Raw point cloud |
| `/tomogram` | `sensor_msgs/PointCloud2` | Traversability layers (intensity = cost) |
| `/pct_path` | `nav_msgs/Path` | Planned trajectory |
| `/pct_marker` | `visualization_msgs/Marker` | Start/end spheres, path waypoints |

---

## Scripts Reference

| Script | Description |
|--------|-------------|
| `run_ros2_interactive.py` | Main interactive ROS2 node. Subscribes to `/clicked_point`, plans on each start+end pair, publishes path and markers. |
| `launch_ros2.sh` | Launches `run_ros2_interactive.py` in the background and opens RViz2. Cleans up both processes on exit. |
| `tomography/scripts/run_standalone.py` | Runs tomography without ROS. Saves pickle to `rsc/tomogram/`. |
| `planner/scripts/plan_standalone.py` | Runs the planner without ROS on a saved tomogram. |

---

## Tunable Parameters

See **PARAMETERS.md** for a full reference of all tunable parameters including:
- Agent dimensions (footprint, collision radius, clearance height)
- Climb and step limits (max slope angle, max step height)
- Map resolution and floor-separation settings
- Planner trajectory style and optimizer weights

---

## Compatibility Fixes Applied

The following issues were found and fixed relative to the original repo:

| Issue | Fix |
|-------|-----|
| CUDA 12/13 NVRTC rejects `float16` in kernel preamble | Changed to `float` in `tomography/scripts/kernels.py` |
| ROS2 rejects positional `PointField` constructor args | Changed to keyword args in `tomography/config/prototype.py` |
| Bundled pybind11 2.11 segfaults with NumPy 2.x | Replaced headers with pybind11 3.0.2 in `3rdparty/pybind11/` |
| `tomography/config` and `planner/config` both named `config` (Python import collision) | Loaded via `importlib.util` under unique names in `run_ros2_interactive.py` |
| `libmetis-gtsam.so` / `libgtsam.so` not found at runtime | Preloaded with `ctypes.CDLL(..., RTLD_GLOBAL)` before imports |

---

## go2_sim_ws 工作空间集成

本仓库位于 `go2_sim_ws/src/nav/pct_planner`，已接入工作空间统一构建，使用 **PGO 导出的 3D 点云地图** 生成 tomogram 后做全局路径规划。

### 1. Python 虚拟环境（uv）

PCT 的 Python 依赖（CuPy / Open3D / NumPy / SciPy）由**工作空间根目录**的 `.venv` 提供，依赖声明在根目录 `pyproject.toml`，版本锁定在 `uv.lock`：

```bash
cd /path/to/go2_sim_ws
uv sync                      # 创建 .venv 并安装依赖（./build.sh 在 .venv 缺失时会自动执行）
source .venv/bin/activate    # 仅手动运行脚本时需要
```

> 本机 CUDA Toolkit 为 11.x，因此依赖 `cupy-cuda11x`；若升级到 CUDA 12，修改根目录 `pyproject.toml` 后重新 `uv lock && uv sync`。

### 2. 构建

```bash
./build.sh --packages-select pct_planner   # 或 ./build.sh 全量构建
```

- 首次配置会自动编译 `3rdparty/` 中的 **GTSAM 4.1.1 + OSQP**（约 5–10 分钟），产物位于 `3rdparty/*/install`，之后重复构建会跳过；第三方库版本与下载地址见 [`3rdparty/README.md`](../../../3rdparty/README.md)。
- pybind11 模块（`a_star` / `traj_opt` / `ele_planner` / `py_map_manager`）与 Python 运行时安装到 `install/pct_planner/share/pct_planner/`。
- 与工作空间的 GTSAM 4.3 隔离：PCT 使用 `3rdparty/` 中的 4.1.1，节点启动时以 `RTLD_GLOBAL` 预加载。

### 3. 运行

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch pct_planner pct_planner.launch.py

# 也可直接运行节点（入口脚本已固定使用 .venv 解释器）
ros2 run pct_planner pct_planner_node --pcd <map.pcd> --tomogram <tomo.pickle>
```

> 本 launch **只启动规划节点，不启动 RViz**；导航栈与可视化由 `ros2 launch bringup nav.launch.py` 负责，独立调试时可另开 `rviz2 -d <share>/pct_planner/rsc/rviz/pct_ros2.rviz`。

默认取 `data/maps/*/map.pcd` 中**最新**的地图；tomogram 缓存在 `data/tomogram/<建图目录名>_<pcd 名>.pickle`，不存在时用 GPU（CuPy）生成，因此首次运行需要可用的 NVIDIA 显卡与驱动。

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `pcd` | 最新 `data/maps/*/map.pcd` | 输入点云 |
| `tomogram` | `data/tomogram/<建图目录名>_<pcd 名>.pickle` | tomogram 缓存路径 |
| `scene` | `Go2` | tomography 场景参数 |
| `frame_id` | `map` | 点云与路径坐标系 |
| `regen_tomo` | `false` | 修改场景参数后置 `true` 重新生成 |
| `use_sim_time` | `false` | 与仿真联调时置 `true` |

```bash
ros2 launch pct_planner pct_planner.launch.py \
  pcd:=$PWD/data/maps/office_pgo_20261126_110744_6lCjMS/map.pcd regen_tomo:=true
```

### 4. RViz2 交互

1. 工具栏选择 **Publish Point**，**点一次目标点**即可：起点自动取机器狗当前位姿（TF `map -> body`，由 `localizer` 与 `fastlio2` 提供）；
2. 起点（绿球）与终点（红球）标记、路径点发布在 `/pct_marker`，路径发布在 `/pct_path`；
3. 点击点的 `z` 用于选择楼层切片，尽量点在 tomogram 彩色层上；
4. 没有定位（无 `map -> body` TF）时，节点会报错提示；此时可加 `--manual-start` 恢复「第一次点击选起点、第二次选终点」的方式，例如：

```bash
ros2 run pct_planner pct_planner_node --pcd <map.pcd> --tomogram <tomo.pickle> --manual-start
```

### 5. Go2 场景参数

`tomography/config/scene_go2.py`（修改后需 `regen_tomo:=true`）：

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `map.resolution` | 0.10 m | 栅格分辨率 |
| `map.ground_h` | `None` | 由点云最低点自动确定 |
| `map.slice_dh` | 0.5 m | 楼层分离窗口 |
| `trav.safe_margin` | 0.35 m | 碰撞安全半径 |
| `trav.inflation` | 0.2 m | 渐变代价区 |
| `trav.interval_min` / `interval_free` | 0.50 / 0.70 m | 最小 / 期望垂直净空 |
| `trav.slope_max` | 0.40 rad (≈23°) | 最大坡度 |
| `trav.step_max` | 0.15 m | 最大跨越台阶 |

### 6. 上游脚本（可选）

`run_ros2_interactive.py`、`tomography/scripts/run_standalone.py` 等上游入口仍然保留，可在源码目录内按上文说明使用（需先 `source .venv/bin/activate`，并已运行过 `planner/build_thirdparty.sh` 与 `planner/build.sh`）。

---

## License

The source code is released under [GPLv2](http://www.gnu.org/licenses/) license.

For commercial use, please contact Bowen Yang [byangar@connect.ust.hk](mailto:byangar@connect.ust.hk).
