cmake_minimum_required(VERSION 3.8)
project(go2_gazebo_hardware)

if (NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif ()

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(gazebo_ros2_control REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(go2_gazebo_hardware_plugins SHARED
        src/go2_gazebo_system.cpp
)
target_include_directories(go2_gazebo_hardware_plugins PUBLIC
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
        "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(go2_gazebo_hardware_plugins
        gazebo_dev
        gazebo_ros
        gazebo_ros2_control
        hardware_interface
        pluginlib
        rclcpp
        rclcpp_lifecycle
)

install(TARGETS go2_gazebo_hardware_plugins
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

pluginlib_export_plugin_description_file(gazebo_ros2_control go2_gazebo_hardware.xml)

ament_export_include_directories(include)
ament_export_dependencies(gazebo_ros2_control hardware_interface rclcpp rclcpp_lifecycle)
ament_package()
