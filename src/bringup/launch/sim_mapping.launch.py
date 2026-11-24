"""Start Gazebo, the selected quadruped, and one FASTLIO2 mapping pipeline."""

import math
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable,
                            TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from scripts import GazeboRosPaths


def _share(package):
    return Path(get_package_share_directory(package))


def _include(package, filename, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(_share(package) / 'launch' / filename)),
        launch_arguments=arguments.items(),
    )


def _file_argument(context, name):
    path = Path(LaunchConfiguration(name).perform(context)).expanduser().absolute()
    if not path.is_file():
        raise RuntimeError(f'{name} is not a file: {path}')
    return str(path)


def _validate_world(world, environment):
    # Use the same exported paths and ordering as the official Gazebo launch.
    model_path, _, resource_path = GazeboRosPaths.get_paths()
    env = dict(environment, GAZEBO_MODEL_DATABASE_URI='')
    for name, exported in (('GAZEBO_MODEL_PATH', model_path),
                           ('GAZEBO_RESOURCE_PATH', resource_path)):
        env[name] = os.pathsep.join(filter(None, (exported, environment.get(name))))
    try:
        result = subprocess.run(['gz', 'sdf', '-p', world], env=env,
                                capture_output=True, text=True, timeout=15)
    except subprocess.TimeoutExpired as error:
        raise RuntimeError(f'Timed out checking world: {world}') from error
    # Gazebo Classic can print unresolved includes but still return zero.
    if result.returncode or 'Error Code ' in result.stderr:
        raise RuntimeError(f'Cannot load world {world}: {result.stderr.strip()}')
    document = ET.fromstring(result.stdout)
    sdf_world = document.find('world')
    if sdf_world is None:
        raise RuntimeError(f'Not a Gazebo world: {world}')
    profiles = sdf_world.findall('physics')
    if profiles:
        active_physics = sdf_world.find('physics[@default="true"]')
        if active_physics is None:
            active_physics = sdf_world.find('physics[@default="1"]')
        if active_physics is None:
            active_physics = profiles[0]
        if active_physics.get('type', 'ode') != 'ode':
            raise RuntimeError(f'Cannot load world {world}: MID360 requires ODE physics')

    # SDFormat expands includes but does not open meshes. Check paths that can
    # be resolved without the source directories of the expanded includes.
    roots = [Path(path) for path in env['GAZEBO_MODEL_PATH'].split(os.pathsep) if path]
    roots.extend([Path.home() / '.gazebo/models', Path('/usr/share/gazebo-11/models')])
    for element in sdf_world.iter('uri'):
        uri = (element.text or '').strip()
        if uri.startswith('model://'):
            exists = any((root / uri[8:]).exists() for root in roots)
        else:
            path = Path(uri.removeprefix('file://'))
            exists = not path.is_absolute() or path.exists()
        if not exists:
            raise RuntimeError(f'Cannot load world {world}: missing resource {uri}')


def _spawn_timed_out(context):
    raise RuntimeError('spawn_entity.py timed out waiting for robot description or Gazebo')


def _after_success(label, *actions, watchdog=None):
    def on_exit(event, context):
        if watchdog is not None:
            watchdog.cancel()
        if context.is_shutdown:
            return []
        if event.returncode:
            raise RuntimeError(f'{label} exited with code {event.returncode}')
        return list(actions)
    return on_exit


def _setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def enabled(name):
        return IfCondition(LaunchConfiguration(name)).evaluate(context)

    model = value('model')
    mode = value('mapping_mode')
    gui = enabled('gui')
    use_sim_time = enabled('use_sim_time')
    time_params = {'use_sim_time': use_sim_time}
    world = _file_argument(context, 'world')
    gazebo_params = _file_argument(context, 'params_file')
    lio_config = _file_argument(context, 'lio_config')

    after_activation = [Node(
        package='fastlio2', executable='lio_node', namespace='fastlio2', output='screen',
        parameters=[time_params, {'config_path': lio_config, 'imu_acc_scale': 1.0}],
        on_exit=_after_success('lio_node'),
    )]
    if mode == 'pgo':
        pgo_config = _file_argument(context, 'pgo_config')
        gtsam = Path(value('gtsam_lib_dir')).expanduser().absolute()
        if not gtsam.is_dir():
            raise RuntimeError(f'gtsam_lib_dir is not a directory: {gtsam}')
        library_path = os.pathsep.join(filter(None, (
            str(gtsam), context.environment.get('LD_LIBRARY_PATH'),
        )))
        after_activation.append(Node(
            package='pgo', executable='pgo_node', namespace='pgo', output='screen',
            parameters=[time_params, {'config_path': pgo_config}],
            additional_env={'LD_LIBRARY_PATH': library_path},
            on_exit=_after_success('pgo_node'),
        ))

    if enabled('rviz'):
        rviz_package = 'pgo' if mode == 'pgo' else 'fastlio2'
        after_activation.append(Node(
            package='rviz2', executable='rviz2', output='screen', parameters=[time_params],
            arguments=['-d', str(_share(rviz_package) / 'rviz' / f'{rviz_package}.rviz')],
        ))

    config = _share(f'{model}_config') / 'config'
    links = config / 'links/links.yaml'
    if model == 'go2':
        description = _share('bringup') / 'urdf/go2_mid360.urdf.xacro'
        controller_params = _share('go2_description') / 'config/ros_control/ros_control.yaml'
        base = 'base_link'
        height = '0.45'
        controllers = ['joint_states_controller', 'joint_group_effort_controller']
        # Preserve the Gazebo foot contacts consumed by the Go2 CHAMP estimator.
        after_activation.append(Node(
            package='champ_gazebo', executable='contact_sensor', output='screen',
            parameters=[time_params, str(links)],
        ))
    else:
        description = _share('bringup') / 'urdf/go2w_mapping.urdf.xacro'
        controller_params = _share('go2w_description') / 'config/joint_controller.yaml'
        base = 'base'
        height = '0.56'
        controllers = ['joint_state_broadcaster', 'joint_group_effort_controller',
                       'joint_group_velocity_controller']
        # The existing high-level publisher is a Tk GUI; headless control uses its ROS topics.
        if gui:
            after_activation.append(_include('go2w_control', 'high_level_publisher.launch.py'))

    pose = {}
    for axis in ('x', 'y', 'z', 'heading'):
        name = f'world_init_{axis}'
        pose[axis] = height if axis == 'z' and value(name) == 'auto' else value(name)
        try:
            if not math.isfinite(float(pose[axis])):
                raise ValueError
        except ValueError as error:
            raise RuntimeError(f'{name} must be a finite number: {pose[axis]}') from error

    _validate_world(world, context.environment)
    gazebo = GroupAction([
        SetEnvironmentVariable('GAZEBO_MODEL_DATABASE_URI', ''),
        _include('gazebo_ros', 'gazebo.launch.py', world=world, params_file=gazebo_params,
                 gui=str(gui).lower(), pause='true', server='true', server_required='true'),
    ])
    champ = GroupAction([_include(
        'champ_bringup', 'bringup.launch.py', robot_name=model, description_path=str(description),
        base_link_frame=base, use_sim_time=str(use_sim_time).lower(), gazebo='true', rviz='false',
        joints_map_path=str(config / 'joints/joints.yaml'),
        links_map_path=str(links),
        gait_config_path=str(config / 'gait/gait.yaml'),
        joint_controller_topic='joint_group_effort_controller/joint_trajectory',
        publish_joint_states='false', publish_foot_contacts='false', close_loop_odom='true',
    )])
    spawn = Node(
        package='gazebo_ros', executable='spawn_entity.py', output='screen',
        arguments=['-entity', model, '-topic', '/robot_description', '-timeout', '60',
                   f'-x={pose["x"]}', f'-y={pose["y"]}', f'-z={pose["z"]}',
                   f'-Y={pose["heading"]}'],
        parameters=[time_params],
    )
    spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=[*controllers, '--controller-manager', '/controller_manager',
                   '--param-file', str(controller_params), '--controller-manager-timeout', '60',
                   '--inactive'],
        parameters=[time_params],
    )
    activate = Node(
        package='bringup', executable='activate_sim_controllers', output='screen',
        arguments=controllers, parameters=[time_params],
    )
    # Humble's spawn_entity timeout only bounds discovery of the spawn service.
    spawn_watchdog = TimerAction(period=60.0, actions=[OpaqueFunction(function=_spawn_timed_out)])
    return [
        RegisterEventHandler(OnProcessExit(
            target_action=activate,
            on_exit=_after_success('activate_sim_controllers', *after_activation))),
        RegisterEventHandler(OnProcessExit(
            target_action=spawner, on_exit=_after_success('controller spawner', activate))),
        RegisterEventHandler(OnProcessExit(
            target_action=spawn,
            on_exit=_after_success('spawn_entity.py', spawner, watchdog=spawn_watchdog))),
        gazebo, champ, spawn, spawn_watchdog,
    ]


def generate_launch_description():
    bringup = FindPackageShare('bringup')
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='go2', choices=['go2', 'go2w']),
        DeclareLaunchArgument('mapping_mode', default_value='lio', choices=['lio', 'pgo']),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution([
            bringup, 'worlds', 'indoor', 'indoor.world']), description='Gazebo world file path'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            FindPackageShare('champ_gazebo'), 'config', 'gazebo.yaml']),
            description='Gazebo ROS parameters for /clock and other server settings'),
        DeclareLaunchArgument('gui', default_value='true', description='Start the Gazebo client'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start mapping RViz'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use Gazebo /clock'),
        DeclareLaunchArgument('lio_config', default_value=PathJoinSubstitution([
            bringup, 'config', 'lio_sim.yaml']), description='FASTLIO2 YAML configuration path'),
        DeclareLaunchArgument('pgo_config', default_value=PathJoinSubstitution([
            FindPackageShare('pgo'), 'config', 'pgo.yaml']),
            description='PGO YAML configuration path'),
        DeclareLaunchArgument(
            'gtsam_lib_dir', default_value='/home/ww/program/3rdparty/gtsam/install/lib',
            description='Library directory prepended for the PGO process'),
        DeclareLaunchArgument('world_init_x', default_value='-1.5',
                              description='Spawn x in metres'),
        DeclareLaunchArgument('world_init_y', default_value='-1.5',
                              description='Spawn y in metres'),
        DeclareLaunchArgument('world_init_z', default_value='auto',
                              description='Spawn height in metres (auto: 0.45 Go2, 0.56 Go2w)'),
        DeclareLaunchArgument('world_init_heading', default_value='0.0',
                              description='Yaw in radians'),
        OpaqueFunction(function=_setup),
    ])
