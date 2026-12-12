"""Configure the navigation stack: FASTLIO2, relocalization, PCT global planner,
SCAN-Planner local planner and RViz.

The stack is meant to run next to the simulation-only entry point:

    # terminal A
    ros2 launch bringup sim.launch.py rviz:=false
    # terminal B
    ros2 launch bringup nav.launch.py x:=0 y:=0 z:=0 yaw:=0

链路：RViz 单击 -> PCT 全局路径（/pct_path）-> SCAN-Planner 局部轨迹（/plan）
-> 速度指令（/cmd_vel）-> Go2 控制器。
"""

import os
from pathlib import Path

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from . import slam
from .launch_utils import enabled, file_argument, share


def _workspace_root():
    """工作空间根目录：取 install 前缀的上一级，回退到 share 路径的固定层级。"""
    prefix = os.environ.get('COLCON_PREFIX_PATH', '')
    if prefix:
        return Path(prefix.split(os.pathsep)[0]).parent
    return share('bringup').parents[3]


def _map_dir(context):
    value = LaunchConfiguration('map_dir').perform(context).strip()
    if value:
        path = Path(value).expanduser().absolute()
    else:
        root = _workspace_root()
        candidates = sorted(root.glob('data/maps/*/map.pcd'))
        if not candidates:
            raise RuntimeError(
                '未找到建图结果：请用 map_dir:=/path/to/run 指定，'
                f'或先由 PGO 保存到 {root}/data/maps/<run>/map.pcd')
        path = candidates[-1].parent
    if not (path / 'map.pcd').is_file():
        raise RuntimeError(f'map_dir 下缺少 map.pcd: {path}')
    return path


def _local_planner_actions(context, use_sim_time):
    """Go2 局部规划：SCAN-Planner 跟踪 /pct_path，并把速度指令发到 /cmd_vel。"""
    frame_id = LaunchConfiguration('frame_id').perform(context)
    return [
        LogInfo(msg=f'局部规划：SCAN-Planner（{frame_id} -> body，输出 /cmd_vel）'),
        Node(
            package='scan_planner', executable='motion_plan', output='screen',
            parameters=[{
                # 坐标系契约：全局与局部规划共用 map，SLAM 链末端为 body。
                'use_sim_time': use_sim_time,
                'frame_id': frame_id,
                'robot_frame': 'body',
                'use_tf_pose': True,
                # 全局路径来自 pct_planner，障碍物来自实时 LIO 世界点云。
                'use_global_path': True,
                'global_path_topic': '/pct_path',
                'use_obstacle_cloud': True,
                'obstacle_cloud_topic': '/fastlio2/world_cloud',
                'obstacle_min_z': 0.2,
                'obstacle_max_z': 1.2,
                # 控制输出：跟踪局部轨迹，发布 Twist 给 Go2 控制器入口。
                'publish_cmd_vel': True,
                'cmd_vel_topic': '/cmd_vel',
                'replan_period': 0.5,
                'local_path_horizon': 10.0,
                'map_inflate_radius': ParameterValue(
                    LaunchConfiguration('local_inflate_radius'), value_type=float),
                'max_linear_vel': ParameterValue(
                    LaunchConfiguration('local_max_vel'), value_type=float),
            }],
        ),
    ]


def setup(context):
    use_sim_time = enabled(context, 'use_sim_time')
    map_dir = _map_dir(context)
    pcd = map_dir / 'map.pcd'

    actions = [
        LogInfo(msg=f'导航栈：地图 {map_dir}'),
        # FASTLIO2 前端：发布 lidar -> body 与 /fastlio2/{body_cloud,lio_odom}。
        *slam.lio_actions(context),
        # 重定位：ICP 对齐当前扫描与地图，发布 map -> lidar。
        Node(
            package='localizer', executable='localizer_node', namespace='localizer',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time, 'config_path': str(
                share('localizer') / 'config' / 'localizer.yaml')}],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                str(share('pct_planner') / 'launch' / 'pct_planner.launch.py')),
            launch_arguments={
                'pcd': str(pcd),
                'tomogram': LaunchConfiguration('tomogram').perform(context).strip(),
                'scene': LaunchConfiguration('scene').perform(context),
                'frame_id': LaunchConfiguration('frame_id').perform(context),
                'regen_tomo': LaunchConfiguration('regen_tomo').perform(context),
                'use_sim_time': str(use_sim_time).lower(),
            }.items(),
        ),
    ]

    if enabled(context, 'local_planner'):
        actions.extend(_local_planner_actions(context, use_sim_time))

    if enabled(context, 'relocalize'):
        actions.append(Node(
            package='bringup', executable='relocalize_once', output='screen',
            arguments=[
                '--pcd', str(pcd),
                '--x', LaunchConfiguration('x').perform(context),
                '--y', LaunchConfiguration('y').perform(context),
                '--z', LaunchConfiguration('z').perform(context),
                '--yaw', LaunchConfiguration('yaw').perform(context),
            ],
        ))

    if enabled(context, 'rviz'):
        rviz_config = file_argument(context, 'rviz_config', default=PathJoinSubstitution([
            FindPackageShare('bringup'), 'config', 'nav.rviz']))
        actions.append(Node(
            package='rviz2', executable='rviz2', output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
            arguments=['-d', rviz_config],
        ))
    return actions


def arguments():
    return [
        DeclareLaunchArgument(
            'map_dir', default_value='',
            description='PGO 建图目录（含 map.pcd）；为空时取 data/maps 下最新一份'),
        DeclareLaunchArgument(
            'tomogram', default_value='',
            description='tomogram pickle 路径；为空时由 pct_planner 按地图名生成'),
        DeclareLaunchArgument(
            'scene', default_value='Go2',
            description='tomography 场景参数（Go2 / Clinic / Building / Plaza）'),
        DeclareLaunchArgument(
            'frame_id', default_value='map',
            description='点云与路径坐标系'),
        DeclareLaunchArgument(
            'regen_tomo', default_value='false',
            description='强制重新生成 tomogram（修改场景参数后需要）'),
        *slam.lio_arguments(),
        DeclareLaunchArgument(
            'local_planner', default_value='true',
            description='是否启动 SCAN-Planner 局部规划（仅 Go2：/pct_path -> /cmd_vel）'),
        DeclareLaunchArgument(
            'local_max_vel', default_value='0.6',
            description='局部规划线速度上限（m/s）'),
        DeclareLaunchArgument(
            'local_inflate_radius', default_value='0.4',
            description='局部障碍物膨胀半径（m），Go2 机身半宽约 0.35 m'),
        DeclareLaunchArgument(
            'relocalize', default_value='true',
            description='是否用下方初始位姿触发一次重定位'),
        DeclareLaunchArgument(
            'x', default_value='0.0',
            description='重定位初始位姿：map 帧下机体 x（m）'),
        DeclareLaunchArgument(
            'y', default_value='0.0',
            description='重定位初始位姿：map 帧下机体 y（m）'),
        DeclareLaunchArgument(
            'z', default_value='0.0',
            description='重定位初始位姿：map 帧下机体 z（m）'),
        DeclareLaunchArgument(
            'yaw', default_value='0.0',
            description='重定位初始位姿：map 帧下机体 yaw（rad）'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='是否启动 RViz（与 sim.launch.py 联调时需给仿真传 rviz:=false）'),
        DeclareLaunchArgument(
            'rviz_config', default_value='',
            description='RViz 配置路径（默认 bringup/config/nav.rviz）'),
    ]
