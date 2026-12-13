#!/usr/bin/env python3

"""
@file      scan_planner.launch.py
@brief     Launch SCAN-Planner together with its RViz2 visualization.
@author    juchunyu <juchunyu@qq.com>
@date      2026-07-23 20:00:01
@copyright Copyright (c) 2025-2026 Institute of Robotics Planning and Control (IRPC).
           All rights reserved.
This launch file starts the planner node using config/scan_planner.yaml as the
single source of truth for all parameters, and optionally loads RViz2.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_share = Path(get_package_share_directory("scan_planner"))
    default_params_file = str(package_share / "config" / "scan_planner.yaml")
    rviz_config = package_share / "rviz" / "rviz.rviz"
    use_rviz = LaunchConfiguration("use_rviz")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value=default_params_file,
                description="Path to the SCAN-Planner ROS 2 parameter YAML file.",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Start RViz2 with the packaged SCAN-Planner configuration.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use the Gazebo /clock when running inside the simulator.",
            ),
            Node(
                package="scan_planner",
                executable="motion_plan",
                name="scan_planner_interactive_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("params_file"),
                    {
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                    },
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", str(rviz_config)],
                output="screen",
                condition=IfCondition(use_rviz),
            ),
        ]
    )
