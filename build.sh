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

colcon build --symlink-install --cmake-args \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DROS_EDITION=ROS2 \
    -DDISTRO_ROS=humble \
    "$@"
