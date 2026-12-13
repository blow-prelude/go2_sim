cmake_minimum_required(VERSION 3.22)
project(scan_planner CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# ============================================================
# 查找依赖包
# ============================================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)

# ============================================================
# 规划核心库（纯 C++ 模块，按依赖顺序添加）
# ============================================================
add_subdirectory(planner/plan_env)        # local_map
add_subdirectory(planner/path_searching)  # path_searching
add_subdirectory(planner/bspline_opt)     # bspline_opt
add_subdirectory(planner/plan_manage)     # scan_planner

# ============================================================
# ROS 2 节点
# ============================================================
add_executable(motion_plan src/trajectory_publisher.cpp)

target_include_directories(motion_plan PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/planner/include
)

target_link_libraries(motion_plan
  scan_planner
  ${Boost_LIBRARIES}
)

ament_target_dependencies(motion_plan
  rclcpp
  nav_msgs
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  visualization_msgs
)

# ============================================================
# 安装
# ============================================================
install(TARGETS motion_plan DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)

install(FILES rviz.rviz DESTINATION share/${PROJECT_NAME}/rviz)

ament_package()
