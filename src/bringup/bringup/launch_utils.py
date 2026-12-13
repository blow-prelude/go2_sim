"""Common launch argument and process handling."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def share(package):
    return Path(get_package_share_directory(package))


def workspace_root():
    """工作空间根目录：优先取 COLCON_PREFIX_PATH 首项上级，回退到 share 路径的固定层级。"""
    prefix = os.environ.get('COLCON_PREFIX_PATH', '')
    if prefix:
        return Path(prefix.split(os.pathsep)[0]).parent
    return share('bringup').parents[3]


def enabled(context, name):
    return IfCondition(LaunchConfiguration(name)).evaluate(context)


def use_sim_time_argument():
    return DeclareLaunchArgument('use_sim_time', default_value='true',
                                 description='Use ROS simulation time from /clock')


def file_argument(context, name, *, default=None):
    value = LaunchConfiguration(name).perform(context)
    if not value and default is not None:
        value = default.perform(context)
    path = Path(value).expanduser().absolute()
    if not path.is_file():
        raise RuntimeError(f'{name} is not a file: {path}')
    return str(path)


def after_success(label, *actions, watchdog=None):
    def on_exit(event, context):
        if watchdog is not None:
            watchdog.cancel()
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError(f'{label} exited with code {event.returncode}')
        return list(actions)
    return on_exit
