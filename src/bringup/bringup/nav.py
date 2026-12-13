"""Configure the navigation stack: FASTLIO2, relocalization, PCT global planner,
SCAN-Planner local planner and RViz.

The stack is meant to run next to the simulation-only entry point:

    # terminal A
    ros2 launch bringup sim.launch.py rviz:=false
    # terminal B
    ros2 launch bringup nav.launch.py x:=0 y:=0 z:=0 yaw:=0
    # 仅写文件、静默终端节点日志：
    ros2 launch bringup nav.launch.py log_screen:=false

链路：RViz 单击 -> PCT 全局路径（/pct_path）-> SCAN-Planner 局部轨迹（/plan）
-> 速度指令（/cmd_vel）-> Go2 控制器。
节点日志默认落盘到 <workspace>/runlog/<YYYYMMDD_HHMMSS>/（含单节点日志与 all.log）。
"""

from pathlib import Path

from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from . import run_log, slam
from .launch_utils import enabled, file_argument, share, workspace_root


def _map_dir(context):
    value = LaunchConfiguration('map_dir').perform(context).strip()
    if value:
        path = Path(value).expanduser().absolute()
    else:
        root = workspace_root()
        candidates = sorted(root.glob('data/maps/*/map.pcd'))
        if not candidates:
            raise RuntimeError(
                '未找到建图结果：请用 map_dir:=/path/to/run 指定，'
                f'或先由 PGO 保存到 {root}/data/maps/<run>/map.pcd')
        path = candidates[-1].parent
    if not (path / 'map.pcd').is_file():
        raise RuntimeError(f'map_dir 下缺少 map.pcd: {path}')
    return path


def _local_planner_actions(context, use_sim_time, *, output='screen'):
    """Go2 局部规划：SCAN-Planner 跟踪 /pct_path，并把速度指令发到 /cmd_vel。

    数值参数全部来自 scan_planner 的 config/scan_planner.yaml（或 local_planner_config）；
    这里只覆盖集成层的坐标系、话题与模式开关。
    """
    frame_id = LaunchConfiguration('frame_id').perform(context)
    custom_config = LaunchConfiguration('local_planner_config').perform(context).strip()
    if custom_config:
        params_path = Path(custom_config).expanduser().resolve()
    else:
        params_path = share('scan_planner') / 'config' / 'scan_planner.yaml'
    if not params_path.is_file():
        raise RuntimeError(f'SCAN-Planner 参数文件不存在: {params_path}')
    params_file = str(params_path)
    return [
        LogInfo(msg=f'局部规划：SCAN-Planner（{frame_id} -> body，输出 /cmd_vel，配置 {params_file}）'),
        Node(
            package='scan_planner', executable='motion_plan', output=output,
            parameters=[params_file, {
                # 坐标系契约：全局与局部规划共用 map，SLAM 链末端为 body。
                'use_sim_time': use_sim_time,
                'frames.planning': frame_id,
                'frames.robot': 'body',
                'frames.use_tf_pose': True,
                # 全局路径来自 pct_planner，障碍物来自实时 LIO 世界点云。
                'inputs.use_global_path': True,
                'inputs.global_path_topic': '/pct_path',
                'inputs.use_obstacle_cloud': True,
                'inputs.obstacle_cloud_topic': '/fastlio2/world_cloud',
                # 控制输出：跟踪局部轨迹，发布 Twist 给 Go2 控制器入口。
                'tracker.publish_cmd_vel': True,
                'tracker.cmd_vel_topic': '/cmd_vel',
            }],
        ),
    ]


def setup(context):
    save_log, log_screen, log_base_dir = run_log.resolve_log_options(context)
    use_sim_time = enabled(context, 'use_sim_time')
    map_dir = _map_dir(context)
    pcd = map_dir / 'map.pcd'

    output = run_log.node_output(log_screen)
    pct_output = 'screen' if log_screen else 'none'

    actions = []
    if save_log:
        _, log_actions, _ = run_log.setup_run_log(
            log_base_dir, exclude_executables=('rviz2',))
        actions.extend(log_actions)

    actions.extend([
        LogInfo(msg=f'导航栈：地图 {map_dir}'),
        # FASTLIO2 前端：发布 lidar -> body 与 /fastlio2/{body_cloud,lio_odom}。
        *slam.lio_actions(context, output=output),
        # 重定位：ICP 对齐当前扫描与地图，发布 map -> lidar。
        Node(
            package='localizer', executable='localizer_node', namespace='localizer',
            output=output,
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
                'output': pct_output,
            }.items(),
        ),
    ])

    if enabled(context, 'local_planner'):
        actions.extend(_local_planner_actions(context, use_sim_time, output=output))

    if enabled(context, 'relocalize'):
        actions.append(Node(
            package='bringup', executable='relocalize_once', output=output,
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
            package='rviz2', executable='rviz2', output=output,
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
            'local_planner_config', default_value='',
            description='SCAN-Planner 参数 YAML 路径（默认 scan_planner/config/scan_planner.yaml）'),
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
        *run_log.arguments(),
    ]
