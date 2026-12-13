# 决策记录：3rdparty 统一与导航栈启动

> 用途：记录「第三方库归置 + pct_planner launch 拆分 + bringup 导航栈启动」的关键决策与理由。
> 状态：已完成（拷打强度：细问）

## 已确定

### D1. 3rdparty 范围：仅 pct 的三个库

把 `gtsam-4.1.1`、`osqp`、`pybind11` 从 `src/nav/pct_planner/planner/lib/3rdparty/` 移到工作空间根目录 `3rdparty/`；`pgo` 依赖的 GTSAM 4.3 与 Sophus 仍留在工作空间外（`/home/ww/program/3rdparty`），另开任务处理。

理由：4.3/Sophus 的搬迁会牵动 `build.sh`、`pgo` 的 `gtsam_lib_dir` 默认值与运行期 `LD_LIBRARY_PATH`，与本次导航栈任务无耦合；先收敛 pct 的私有依赖。

### D2. 第三方源码不入库、不提供下载脚本

`3rdparty/*` 不提交 git（`README.md` 除外），仅用 `3rdparty/README.md` 记录每个库的版本、项目地址与放置路径；构建失败时的报错指向该文档。

理由：用户明确要求「仅用文档说明，不要下载脚本」；同时避免 ~76M 源码进入仓库。

### D3. pct 的 launch 只启动规划节点

`src/nav/pct_planner/launch/pct_planner.launch.py` 不再启动 RViz（默认 `rviz:=false`），RViz 统一由 bringup 导航栈负责；pct 包保留自己的 rviz 配置供独立调试。

理由：算法包不承担可视化职责，避免与导航栈双开 RViz。

### D4. 导航栈地图入口用建图目录

`nav.launch.py` 以 `map_dir:=data/maps/<run>`（默认最新一份）为入口，内部取 `map.pcd` 传给 pct；为后续重定位预留同目录下的 `patches/` 与 `poses.txt`。

理由：PGO 的保存单位是目录，`localizer` 需要关键帧与位姿，单文件 `map.pcd` 无法覆盖。

### D5. 导航栈的实现位置与配合方式（按现有架构推定）

- 逻辑放 `src/bringup/bringup/nav.py`，`src/bringup/launch/nav.launch.py` 只做薄壳，与 `sim.py`/`slam.py` 一致。
- 与仿真的配合为两个终端：`sim.launch.py rviz:=false` + `nav.launch.py`；nav 不反向 Include sim，也不新增组合入口。
- nav 通过 `IncludeLaunchDescription` 复用 pct 的 launch（传 `pcd`/`tomogram`/`scene`/`regen_tomo`），不重复实现节点启动。

理由：沿用 bringup 既有分层；用户已说明「配合使用」，不额外造组合 launch。

### D6. 导航栈新建自己的 RViz 配置

新建 `src/bringup/config/nav.rviz`（固定帧 `map`，显示 `/global_points`、`/tomogram`、`/pct_path`、`/pct_marker` 与 Grid/TF），后续局部规划、机器人模型等图层加在这里；pct 的 `pct_ros2.rviz` 仅用于其独立调试。

理由：导航栈的可视化会随算法栈扩展，不应绑定在某个算法包内。

### D7. lio 与重定位只留注释与扩展点

`nav.py` 中保留清晰注释与接入位置，不暴露 `start_lio` / `start_localization` 之类的无效参数。

理由：能设却不生效的参数比没有参数更容易误导。

## 待定

（无关键未知；安装树内第三方库路径、tomogram 命名复用等实现细节由执行方决定。）

## 执行记录

- 第三方库：`gtsam-4.1.1`、`osqp`、`pybind11` 已移至 `3rdparty/`；引用同步更新（`build_thirdparty.sh`、`planner/build.sh`、`planner/lib/CMakeLists.txt`、`smoothing/CMakeLists.txt`、`plan_standalone.py`、`plan_ros2.py`、`run_ros2_interactive.py`、`run_clinic.sh`、`pct_planner` 的 `CMakeLists.txt` 与节点预加载路径）。安装树内第三方库改放 `share/pct_planner/3rdparty/`。
- `3rdparty/README.md` 记录版本与地址；`.gitignore` 只放行 `README.md` 与 `COLCON_IGNORE`；`COLCON_IGNORE` 避免 colcon 把第三方源码当工作空间包（曾导致 `pybind11`/`gtsam`/`osqp` 被误编译）。
- `pct_planner.launch.py` 只启动节点，新增 `use_sim_time`（默认 `false`）。
- 新增 `bringup/bringup/nav.py`、`bringup/launch/nav.launch.py`、`bringup/config/nav.rviz`；`bringup/package.xml` 增加 `pct_planner` 依赖。
- 验证：`./build.sh` 全量 28 个包通过；`ros2 launch bringup nav.launch.py rviz:=false tomogram:=<pickle>` 正常起节点，两次 `/clicked_point` 得到 37 点 `/pct_path`；`ros2 launch pct_planner pct_planner.launch.py` 只起节点不起 RViz。

## 第二轮：接入 LIO 与重定位

### D8. 导航栈直接启动 LIO 与 localizer，不走 localizer 自带 launch

`nav.py` 复用 `slam.lio_actions()` 启动 FASTLIO2（namespace `fastlio2`、`lio_sim.yaml`），并直接启动 `localizer/localizer_node`（namespace `localizer`、包内 `localizer.yaml`），不 Include `localizer_launch.py`。

理由：`localizer_launch.py` 会再起一份 LIO（用 `lio.yaml` 而非仿真配置）和一个 RViz，与导航栈冲突；拆出 `lio_actions()/lio_arguments()` 让 `slam.py` 与 `nav.py` 共用同一份 LIO 配置。

### D9. 初始位姿用 `x/y/z/yaw`，由一次性客户端调用服务

`nav.launch.py` 暴露 `x`/`y`/`z`/`yaw`（默认 0）与 `relocalize` 开关，通过 `bringup/scripts/relocalize_once` 等待并调用 `/localizer/relocalize`（`pcd_path` 取 `map_dir/map.pcd`），不要求操作员在 RViz 点 2D Pose Estimate。

语义：初始位姿是 **map 帧下的机体位姿**，`map` 原点为建图起点；建图与导航出生点一致时全取 0，出生点偏移时传偏移量。该语义来自 LIO/PGO 的 map 定义（首帧位姿为原点），无法用世界坐标替代。

验证：`ros2 launch bringup nav.launch.py rviz:=false x:=1 y:=0.5 z:=0 yaw:=0.3` 下 `relocalize_once` 成功调用服务；用与 `map.pcd` 匹配的假 LIO 数据驱动 localizer 后，`/localizer/relocalize_check`（`code: 0`）返回 `valid: true`，TF `map -> lidar` 为单位变换。Gazebo 因本机无可用 GLX 无法启动，仿真侧联调待在有显示/GPU 的机器上复验。

## 第三轮：单击规划

### D10. 起点取机器人当前位姿，RViz 单击一次即规划

`/clicked_point` 只作为终点；起点通过 TF `map -> <robot_frame>`（默认 `body`，可用 `--robot-frame` 覆盖）取机器狗当前位姿。TF 不可用时明确报错，不静默回退；保留 `--manual-start` 作为无定位时的手动两点选择。

理由：导航栈已具备 `map -> lidar -> body` 的定位链，起点不应再由人工点选；`--manual-start` 仅作为离线调试出口。

附带修正：`_plan` 在调用 C++ 规划器前校验起点/终点是否落在 tomogram 网格内——`Astar::Search` 直接索引 `grid_map_[start[0]][start[2]][start[1]]`，越界会触发未定义行为；现在越界直接拒绝并提示。

验证：nav 栈 + 假 LIO 数据下单击 `(2, 2)` 得到 10 点路径（起点取 TF 的 `0, 0`）；点击 `(6, 6)` 报「超出地图范围」；`--manual-start` 两次点击仍得到 19 点路径。




