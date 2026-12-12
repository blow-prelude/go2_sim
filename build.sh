#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"

# ROS setup 脚本会引用未定义变量。
set +u
source /opt/ros/humble/setup.bash
set -u

export CMAKE_PREFIX_PATH="/home/ww/program/3rdparty/gtsam/install:/home/ww/program/3rdparty/Sophus/install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
# 优先使用 GTSAM 4.3，避免加载 /usr/local/lib 中的旧版本。
export LD_LIBRARY_PATH="/home/ww/program/3rdparty/gtsam/install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

# Go2 RL 控制器的推理运行时（见 README 的第三方依赖说明）。
THIRDPARTY_DIR="$SCRIPT_DIR/3rdparty"
export Torch_DIR="$THIRDPARTY_DIR/libtorch/share/cmake/Torch"
export ONNXRUNTIME_ROOT="$THIRDPARTY_DIR/onnxruntime"
export CMAKE_PREFIX_PATH="$THIRDPARTY_DIR/libtorch:$THIRDPARTY_DIR/onnxruntime:$CMAKE_PREFIX_PATH"
export LD_LIBRARY_PATH="$THIRDPARTY_DIR/libtorch/lib:$THIRDPARTY_DIR/onnxruntime/lib:$LD_LIBRARY_PATH"

colcon build --symlink-install --cmake-args \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DROS_EDITION=ROS2 \
    -DDISTRO_ROS=humble \
    "$@"
