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

# PCT planner 的 Python 依赖（CuPy / Open3D / NumPy）由根目录 .venv 提供，使用 uv 管理。
# 构建时无需激活该环境：pct_planner 的 CMake 会直接引用 .venv 中的解释器。
if [ ! -x "$SCRIPT_DIR/.venv/bin/python" ]; then
    echo "[build.sh] 初始化 Python 虚拟环境（uv sync）..."
    if ! command -v uv >/dev/null 2>&1; then
        echo "[build.sh] 未找到 uv，请先安装：https://docs.astral.sh/uv/" >&2
        exit 1
    fi
    uv sync --project "$SCRIPT_DIR"
fi

colcon build --symlink-install --cmake-args \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DROS_EDITION=ROS2 \
    -DDISTRO_ROS=humble \
    "$@"
