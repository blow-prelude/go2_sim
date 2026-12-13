"""Configure a FASTLIO2 front end and optional PGO back end."""

import os
from pathlib import Path

from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from .launch_utils import after_success, enabled, file_argument


def lio_actions(context, *, output='screen'):
    time_params = {'use_sim_time': enabled(context, 'use_sim_time')}
    lio_config = file_argument(context, 'lio_config')
    return [Node(
        package='fastlio2', executable='lio_node', namespace='fastlio2', output=output,
        parameters=[time_params, {'config_path': lio_config, 'imu_acc_scale': 1.0}],
        on_exit=after_success('lio_node'),
    )]


def lio_arguments():
    return [DeclareLaunchArgument('lio_config', default_value=PathJoinSubstitution([
        FindPackageShare('bringup'), 'config', 'lio_sim.yaml']),
        description='FASTLIO2 YAML configuration path')]


def setup(context):
    time_params = {'use_sim_time': enabled(context, 'use_sim_time')}
    actions = lio_actions(context)
    if LaunchConfiguration('mapping_mode').perform(context) == 'pgo':
        pgo_config = file_argument(context, 'pgo_config', default=PathJoinSubstitution([
            FindPackageShare('pgo'), 'config', 'pgo.yaml']))
        gtsam = Path(LaunchConfiguration('gtsam_lib_dir').perform(context)).expanduser().absolute()
        if not gtsam.is_dir():
            raise RuntimeError(f'gtsam_lib_dir is not a directory: {gtsam}')
        library_path = os.pathsep.join(filter(None, (
            str(gtsam), context.environment.get('LD_LIBRARY_PATH'),
        )))
        actions.append(Node(
            package='pgo', executable='pgo_node', namespace='pgo', output='screen',
            parameters=[time_params, {'config_path': pgo_config}],
            additional_env={'LD_LIBRARY_PATH': library_path},
            on_exit=after_success('pgo_node'),
        ))
    return actions


def arguments():
    return [
        DeclareLaunchArgument('mapping_mode', default_value='lio', choices=['lio', 'pgo']),
        *lio_arguments(),
        DeclareLaunchArgument('pgo_config', default_value='',
                              description='PGO YAML path (empty: use pgo/config/pgo.yaml)'),
        DeclareLaunchArgument(
            'gtsam_lib_dir', default_value='/home/ww/program/3rdparty/gtsam/install/lib',
            description='Library directory prepended for the PGO process'),
    ]
