# 第三方依赖

本目录集中存放工作空间的第三方库。**源码与安装产物不入库**（仅本文件受版本管理），克隆后按下表手动获取并放置。

> 本工作空间不提供下载脚本，避免与上游发布方式、网络环境耦合；版本与地址以下表为准。

## 目录内容

| 目录 | 版本 | 项目地址 | 用途 |
| --- | --- | --- | --- |
| `gtsam-4.1.1/` | 4.1.1 | <https://github.com/borglab/gtsam/releases/tag/4.1.1> | `pct_planner` 轨迹优化（随包编译） |
| `osqp/` | 0.6.2 | <https://github.com/osqp/osqp/releases/tag/v0.6.2> | `pct_planner` 平滑模块的 QP 求解 |
| `pybind11/` | 3.0.2 | <https://github.com/pybind/pybind11/releases/tag/v3.0.2> | `pct_planner` 的 Python 绑定头文件（3.x 才兼容 NumPy 2） |
| `libtorch/` | 2.5.0+cpu | <https://download.pytorch.org/libtorch/cpu/libtorch-cxx11-abi-shared-with-deps-2.5.0%2Bcpu.zip> | Go2 RL 策略推理（`rl_quadruped_controller`） |
| `onnxruntime/` | 1.23.2 | <https://github.com/microsoft/onnxruntime/releases/tag/v1.23.2> | Go2 RL 策略推理 |

放置约定：

- `gtsam-4.1.1/`、`osqp/`、`pybind11/` 放**源码**（上游 release 包解压），不需要预编译。
- `libtorch/` 解压后目录名保持 `libtorch`；`onnxruntime/` 由 `onnxruntime-linux-x64-1.23.2` 重命名而来。
- `COLCON_IGNORE` 让 colcon 跳过本目录，避免把第三方源码当成工作空间包编译。

## 编译方式

- `gtsam-4.1.1` 与 `osqp`：`pct_planner` 首次 CMake 配置时自动执行 `src/nav/pct_planner/planner/build_thirdparty.sh`，产物落在各自目录下的 `install/`；重复构建会跳过。
- `libtorch` 与 `onnxruntime`：由根目录 `build.sh` 注入 `Torch_DIR`、`ONNXRUNTIME_ROOT`、`CMAKE_PREFIX_PATH` 与 `LD_LIBRARY_PATH`。
- `pybind11`：纯头文件，无需编译。

## 工作空间外的依赖（尚未纳入本目录）

以下库仍安装在 `/home/ww/program/3rdparty`，由 `build.sh` 以绝对路径引用；后续迁移到本目录时需要同步修改 `build.sh` 与 `pgo` 的 `gtsam_lib_dir` 默认值。

| 库 | 版本 | 项目地址 | 当前安装路径 |
| --- | --- | --- | --- |
| GTSAM | 4.3.2 | <https://github.com/borglab/gtsam> | `/home/ww/program/3rdparty/gtsam/install` |
| Sophus | 1.22.10 | <https://github.com/strasdat/Sophus> | `/home/ww/program/3rdparty/Sophus/install` |
