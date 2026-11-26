"""Start FASTLIO2 mapping without starting a simulator or RViz."""

from launch import LaunchDescription
from launch.actions import OpaqueFunction

from bringup import slam
from bringup.launch_utils import use_sim_time_argument


def generate_launch_description():
    return LaunchDescription([
        use_sim_time_argument(),
        *slam.arguments(),
        OpaqueFunction(function=slam.setup),
    ])
