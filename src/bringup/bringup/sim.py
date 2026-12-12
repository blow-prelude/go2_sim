"""Configure Gazebo, the robot, its controllers, and optional RViz."""

import math
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from scripts import GazeboRosPaths

import xacro

from .launch_utils import after_success, enabled, file_argument, share


def _include(package, filename, **arguments):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share(package) / 'launch' / filename)),
        launch_arguments=arguments.items(),
    )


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


def setup(context, *, on_ready=(), default_rviz_config=None):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    model = value('model')
    gui = enabled(context, 'gui')
    use_sim_time = enabled(context, 'use_sim_time')
    time_params = {'use_sim_time': use_sim_time}
    world = file_argument(context, 'world')
    gazebo_params = file_argument(context, 'params_file')

    after_activation = [LogInfo(msg='Simulation ready: controllers active and MID360 IMU steady')]
    if enabled(context, 'rviz'):
        if default_rviz_config is None:
            default_rviz_config = PathJoinSubstitution([FindPackageShare('bringup'),
                                                        'config', 'sim.rviz'])
        rviz_config = file_argument(context, 'rviz_config', default=default_rviz_config)
        after_activation.append(Node(
            package='rviz2', executable='rviz2', output='screen', parameters=[time_params],
            arguments=['-d', rviz_config],
        ))

    description = share('bringup') / 'urdf' / f'{model}_mid360.urdf.xacro'
    config = share(f'{model}_config') / 'config'
    links = config / 'links/links.yaml'
    champ = []
    launch_extras = []
    if model == 'go2':
        # Go2 runs the RL locomotion stack: one ros2_control system in Gazebo,
        # joint state broadcasting, the policy controller and a ground-truth TF
        # source for standalone RViz. CHAMP is not started for this model.
        controller_params = share('go2_description') / 'config/ros_control/rl_controller.yaml'
        height = '0.45'
        controllers = ['joint_state_broadcaster', 'rl_quadruped_controller']
        robot_description = xacro.process_file(
            str(description), mappings={'controller_config': str(controller_params)}).toxml()
        launch_extras.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher', output='screen',
            parameters=[time_params, {
                'robot_description': ParameterValue(robot_description, value_type=str),
                'publish_frequency': 200.0,
            }],
        ))
        launch_extras.extend([
            Node(package='bringup', executable='ground_truth_tf', output='screen',
                 parameters=[time_params]),
            Node(package='bringup', executable='control_input_adapter', output='screen',
                 parameters=[time_params, {
                     'autostart': ParameterValue(
                         LaunchConfiguration('rl_autostart'), value_type=bool),
                 }]),
        ])
    else:
        controller_params = share('go2w_description') / 'config/joint_controller.yaml'
        base = 'base'
        height = '0.56'
        controllers = ['joint_state_broadcaster', 'joint_group_effort_controller',
                       'joint_group_velocity_controller']
        # The existing high-level publisher is a Tk GUI; headless control uses its ROS topics.
        if gui:
            after_activation.append(_include('go2w_control', 'high_level_publisher.launch.py'))
        champ = [GroupAction([_include(
            'champ_bringup', 'bringup.launch.py', robot_name=model,
            description_path=str(description),
            base_link_frame=base, use_sim_time=str(use_sim_time).lower(), gazebo='true',
            rviz='false',
            joints_map_path=str(config / 'joints/joints.yaml'),
            links_map_path=str(links),
            gait_config_path=str(config / 'gait/gait.yaml'),
            joint_controller_topic='joint_group_effort_controller/joint_trajectory',
            publish_joint_states='false', publish_foot_contacts='false', close_loop_odom='true',
        )])]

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
            on_exit=after_success('activate_sim_controllers', *after_activation, *on_ready))),
        RegisterEventHandler(OnProcessExit(
            target_action=spawner, on_exit=after_success('controller spawner', activate))),
        RegisterEventHandler(OnProcessExit(
            target_action=spawn,
            on_exit=after_success('spawn_entity.py', spawner, watchdog=spawn_watchdog))),
        gazebo, *champ, spawn, spawn_watchdog, *launch_extras,
    ]


def arguments():
    return [
        DeclareLaunchArgument('model', default_value='go2', choices=['go2', 'go2w']),
        DeclareLaunchArgument('world', default_value=PathJoinSubstitution([
            FindPackageShare('bringup'), 'worlds', 'indoor', 'indoor.world']),
            description='Gazebo world file path'),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution([
            FindPackageShare('champ_gazebo'), 'config', 'gazebo.yaml']),
            description='Gazebo ROS parameters for /clock and other server settings'),
        DeclareLaunchArgument('gui', default_value='true', description='Start the Gazebo client'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('rviz_config', default_value='',
                              description='RViz config path (empty: use the entry point default)'),
        DeclareLaunchArgument('world_init_x', default_value='1.5',
                              description='Spawn x in metres'),
        DeclareLaunchArgument('world_init_y', default_value='1.5',
                              description='Spawn y in metres'),
        DeclareLaunchArgument('world_init_z', default_value='auto',
                              description='Spawn height in metres (auto: 0.45 Go2, 0.56 Go2w)'),
        DeclareLaunchArgument('world_init_heading', default_value='0.0',
                              description='Yaw in radians'),
        DeclareLaunchArgument('rl_autostart', default_value='true', choices=['true', 'false'],
                              description='Automatically stand up and enter RL (Go2 only)'),
    ]
