"""Start SLAM when the selected simulation is ready."""

from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from bringup import sim, slam
from bringup.launch_utils import use_sim_time_argument


def _setup(context):
    mode = LaunchConfiguration('mapping_mode').perform(context)
    rviz_package = 'pgo' if mode == 'pgo' else 'fastlio2'
    mapping_rviz = PathJoinSubstitution([FindPackageShare(rviz_package), 'rviz',
                                         f'{rviz_package}.rviz'])
    return sim.setup(context, on_ready=slam.setup(context), default_rviz_config=mapping_rviz)


def generate_launch_description():
    return LaunchDescription([
        use_sim_time_argument(),
        *sim.arguments(),
        *slam.arguments(),
        OpaqueFunction(function=_setup),
    ])
