cmake_minimum_required(VERSION 3.13.0)
project(planning_core CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED true)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_FLAGS "-Wall -Wextra")
set(CMAKE_CXX_FLAGS_DEBUG "-g")
set(CMAKE_CXX_FLAGS_RELEASE "-O2")
set(CMAKE_CXX_FLAGS  "${CMAKE_CXX_FLAGS} -march=native") # have to enable because of gtsam

# 第三方库统一放在工作空间根目录 3rdparty/；独立构建时按相对路径回退。
if(NOT DEFINED PCT_THIRDPARTY_DIR)
  get_filename_component(PCT_THIRDPARTY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../../../../../3rdparty ABSOLUTE)
endif()

set(GTSAM_DIR ${PCT_THIRDPARTY_DIR}/gtsam-4.1.1/install/lib/cmake/GTSAM)

find_package(GTSAM REQUIRED)
find_package(Eigen3 REQUIRED)
include_directories(
  src
  ${EIGEN3_INCLUDE_DIR}
  ${GTSAM_INCLUDE_DIR}
)

add_subdirectory(src/common)
add_subdirectory(${PCT_THIRDPARTY_DIR}/pybind11 ${CMAKE_CURRENT_BINARY_DIR}/pybind11)
add_subdirectory(src/a_star)
add_subdirectory(src/trajectory_optimization)
add_subdirectory(src/map_manager)
add_subdirectory(src/ele_planner)