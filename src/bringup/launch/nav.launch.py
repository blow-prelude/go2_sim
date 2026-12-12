"""Start the navigation stack: PCT global planner + SCAN-Planner local planner (Go2).

Pair with the simulation-only entry point:

    # terminal A
    ros2 launch bringup sim.launch.py rviz:=false
    # terminal B
    ros2 launch bringup nav.launch.py
"""

from launch import LaunchDescription
from launch.actions import OpaqueFunction

from bringup import nav
from bringup.launch_utils import use_sim_time_argument


def generate_launch_description():
    return LaunchDescription([
        use_sim_time_argument(),
        *nav.arguments(),
        OpaqueFunction(function=nav.setup),
    ])
