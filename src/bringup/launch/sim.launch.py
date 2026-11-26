"""Start the selected Go2/Go2w simulation without SLAM."""

from launch import LaunchDescription
from launch.actions import OpaqueFunction

from bringup import sim
from bringup.launch_utils import use_sim_time_argument


def generate_launch_description():
    return LaunchDescription([
        use_sim_time_argument(),
        *sim.arguments(),
        OpaqueFunction(function=sim.setup),
    ])
