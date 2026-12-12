#!/usr/bin/env python3

"""
@file      scan_planner.launch.py
@brief     Launch SCAN-Planner together with its RViz2 visualization.
@author    juchunyu <juchunyu@qq.com>
@date      2026-07-23 20:00:01
@copyright Copyright (c) 2025-2026 Institute of Robotics Planning and Control (IRPC).
           All rights reserved.
This launch file starts the planner node and loads the packaged RViz configuration.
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
    rviz_config = package_share / "rviz" / "rviz.rviz"
    use_rviz = LaunchConfiguration("use_rviz")

    def typed(name, value_type):
        return ParameterValue(LaunchConfiguration(name), value_type=value_type)

    return LaunchDescription(
        [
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
            DeclareLaunchArgument(
                "frame_id",
                default_value="map",
                description="Planning frame; use 'lidar' when FASTLIO2 runs without PGO.",
            ),
            DeclareLaunchArgument(
                "robot_frame",
                default_value="body",
                description="Robot body frame of the SLAM TF chain (map -> lidar -> body).",
            ),
            DeclareLaunchArgument(
                "use_tf_pose",
                default_value="true",
                description="Take the current pose from TF instead of /initialpose.",
            ),
            DeclareLaunchArgument(
                "use_obstacle_cloud",
                default_value="true",
                description="Use the SLAM world cloud as obstacle input instead of RViz clicks.",
            ),
            DeclareLaunchArgument(
                "obstacle_cloud_topic",
                default_value="/fastlio2/world_cloud",
                description="PointCloud2 topic consumed as obstacle input.",
            ),
            DeclareLaunchArgument(
                "replan_period",
                default_value="1.0",
                description="Minimum interval in seconds between two replans.",
            ),
            DeclareLaunchArgument(
                "map_inflate_radius",
                default_value="0.5",
                description="Obstacle inflation radius in meters (Go2 body radius is ~0.35 m).",
            ),
            DeclareLaunchArgument(
                "use_global_path",
                default_value="false",
                description="Subscribe a global planner path instead of RViz clicked points.",
            ),
            DeclareLaunchArgument(
                "global_path_topic",
                default_value="/pct_path",
                description="Global reference path topic (used when use_global_path is true).",
            ),
            DeclareLaunchArgument(
                "local_path_horizon",
                default_value="10.0",
                description="Reference path length kept for local planning, meters (0: whole path).",
            ),
            DeclareLaunchArgument(
                "publish_cmd_vel",
                default_value="false",
                description="Track the local trajectory and publish Twist commands.",
            ),
            DeclareLaunchArgument(
                "cmd_vel_topic",
                default_value="/cmd_vel",
                description="Velocity command topic for the robot controller.",
            ),
            DeclareLaunchArgument(
                "max_linear_vel",
                default_value="0.6",
                description="Maximum linear velocity in m/s.",
            ),
            DeclareLaunchArgument(
                "max_angular_vel",
                default_value="1.0",
                description="Maximum angular velocity in rad/s.",
            ),
            Node(
                package="scan_planner",
                executable="motion_plan",
                name="scan_planner_interactive_node",
                output="screen",
                parameters=[{
                    "use_sim_time": typed("use_sim_time", bool),
                    "frame_id": typed("frame_id", str),
                    "robot_frame": typed("robot_frame", str),
                    "use_tf_pose": typed("use_tf_pose", bool),
                    "use_obstacle_cloud": typed("use_obstacle_cloud", bool),
                    "obstacle_cloud_topic": typed("obstacle_cloud_topic", str),
                    "replan_period": typed("replan_period", float),
                    "map_inflate_radius": typed("map_inflate_radius", float),
                    "use_global_path": typed("use_global_path", bool),
                    "global_path_topic": typed("global_path_topic", str),
                    "local_path_horizon": typed("local_path_horizon", float),
                    "publish_cmd_vel": typed("publish_cmd_vel", bool),
                    "cmd_vel_topic": typed("cmd_vel_topic", str),
                    "max_linear_vel": typed("max_linear_vel", float),
                    "max_angular_vel": typed("max_angular_vel", float),
                }],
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
