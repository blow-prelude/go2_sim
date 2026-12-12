cmake_minimum_required(VERSION 3.22)
project(pct_planner CXX)

find_package(ament_cmake REQUIRED)

set(PCT_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR})
set(PCT_LIB_DIR ${PCT_SOURCE_DIR}/planner/lib)

# 工作空间根目录、统一第三方库目录与 uv 虚拟环境。
get_filename_component(PCT_WORKSPACE_ROOT ${PCT_SOURCE_DIR}/../../.. ABSOLUTE)
set(PCT_THIRDPARTY_DIR ${PCT_WORKSPACE_ROOT}/3rdparty)
set(PCT_GTSAM_PREFIX ${PCT_THIRDPARTY_DIR}/gtsam-4.1.1/install)
set(PCT_OSQP_PREFIX ${PCT_THIRDPARTY_DIR}/osqp/install)
get_filename_component(PCT_VENV_PYTHON ${PCT_WORKSPACE_ROOT}/.venv/bin/python ABSOLUTE)
if(NOT EXISTS ${PCT_VENV_PYTHON})
  message(FATAL_ERROR
    "pct_planner 需要工作空间根目录的 uv 虚拟环境：${PCT_WORKSPACE_ROOT}/.venv\n"
    "请先执行 `uv sync`（或直接使用 ./build.sh，它会自动同步虚拟环境）。")
endif()

# ---------------------------------------------------------------------------
# 第三方库：GTSAM 4.1.1 + OSQP（位于 3rdparty/，仅首次配置时编译，约 5-10 分钟）
# ---------------------------------------------------------------------------
if(NOT EXISTS ${PCT_GTSAM_PREFIX}/lib/libgtsam.so OR NOT EXISTS ${PCT_OSQP_PREFIX}/lib/libosqp.a)
  message(STATUS "pct_planner: 编译 3rdparty 中的 GTSAM 4.1.1 与 OSQP（首次配置，约 5-10 分钟）")
  execute_process(
    COMMAND bash ${PCT_SOURCE_DIR}/planner/build_thirdparty.sh
    WORKING_DIRECTORY ${PCT_SOURCE_DIR}/planner
    RESULT_VARIABLE PCT_THIRDPARTY_RESULT)
  if(NOT PCT_THIRDPARTY_RESULT EQUAL 0)
    message(FATAL_ERROR
      "pct_planner: GTSAM / OSQP 编译失败。请确认 ${PCT_THIRDPARTY_DIR} 下存在 "
      "gtsam-4.1.1、osqp、pybind11（版本与下载地址见 3rdparty/README.md）。")
  endif()
endif()

# ---------------------------------------------------------------------------
# pybind11 规划核心（a_star / traj_opt / ele_planner / py_map_manager）
# ---------------------------------------------------------------------------
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/lib)
set(CMAKE_INSTALL_RPATH "$ORIGIN")
# 显式使用新版 FindPython：pybind11 会沿用已找到的 Python，避免退回到
# CMake 3.22 中不存在的 python3_add_library。
set(Python_EXECUTABLE ${PCT_VENV_PYTHON})
find_package(Python 3.6 REQUIRED COMPONENTS Interpreter Development)
add_subdirectory(${PCT_LIB_DIR} ${CMAKE_CURRENT_BINARY_DIR}/lib)

# ---------------------------------------------------------------------------
# Python 运行时：保持上游目录布局，脚本按 ROOT 相对路径解析 rsc / 动态库
# ---------------------------------------------------------------------------
install(DIRECTORY planner/scripts planner/config
  DESTINATION share/${PROJECT_NAME}/planner
  PATTERN "__pycache__" EXCLUDE)
install(DIRECTORY tomography/scripts tomography/config
  DESTINATION share/${PROJECT_NAME}/tomography
  PATTERN "__pycache__" EXCLUDE)
install(DIRECTORY rsc/rviz
  DESTINATION share/${PROJECT_NAME}/rsc)

install(TARGETS a_star traj_opt ele_planner py_map_manager
                a_star_search gpmp_optimizer map_manager ele_planner_lib common_smoothing
  LIBRARY DESTINATION share/${PROJECT_NAME}/planner/lib)
install(DIRECTORY ${PCT_GTSAM_PREFIX}/lib/
  DESTINATION share/${PROJECT_NAME}/3rdparty/gtsam-4.1.1/install/lib
  FILES_MATCHING PATTERN "libgtsam.so*" PATTERN "libmetis*")

# ---------------------------------------------------------------------------
# 节点与启动文件
# ---------------------------------------------------------------------------
# Python 脚本以符号链接安装，改动后无需重新配置；入口包装脚本固定使用 .venv 解释器，
# 使 ros2 run / ros2 launch 无需手动激活虚拟环境。
install(PROGRAMS scripts/pct_planner_node.py DESTINATION lib/${PROJECT_NAME})
configure_file(scripts/pct_planner_node.sh.in
  ${CMAKE_CURRENT_BINARY_DIR}/pct_planner_node @ONLY)
file(CHMOD ${CMAKE_CURRENT_BINARY_DIR}/pct_planner_node
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)
install(PROGRAMS ${CMAKE_CURRENT_BINARY_DIR}/pct_planner_node
  DESTINATION lib/${PROJECT_NAME})
configure_file(launch/pct_planner.launch.py.in
  ${CMAKE_CURRENT_BINARY_DIR}/pct_planner.launch.py @ONLY)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/pct_planner.launch.py
  DESTINATION share/${PROJECT_NAME}/launch)

ament_package()
