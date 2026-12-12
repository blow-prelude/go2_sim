ROOT_DIR=$(cd $(dirname "$0"); pwd)
# 第三方源码统一放在工作空间根目录 3rdparty/（版本与地址见 3rdparty/README.md）。
THIRDPARTY_DIR=$(cd "${ROOT_DIR}/../../../.." && pwd)/3rdparty

# build gtsam
cd ${THIRDPARTY_DIR}/gtsam-4.1.1
rm -rf build install
mkdir build install
cd build
cmake .. -DCMAKE_INSTALL_PREFIX="../install" -DCMAKE_BUILD_TYPE=Release -DGTSAM_USE_SYSTEM_EIGEN=ON
make -j6 && make install

# build osqp
cd ${THIRDPARTY_DIR}/osqp
rm -rf build install
mkdir build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX="../install" -DCMAKE_BUILD_TYPE=Release
make -j4 && make install
