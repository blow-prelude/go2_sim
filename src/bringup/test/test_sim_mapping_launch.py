import importlib.util
from importlib.machinery import SourceFileLoader
from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, TimerAction)
from launch.events.process import ProcessExited
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
import pytest
from sensor_msgs.msg import Imu
import xacro
import yaml


LAUNCH_FILE = Path(__file__).resolve().parents[1] / 'launch/sim_mapping.launch.py'


def load_entry(filename):
    path = LAUNCH_FILE.with_name(filename)
    assert path.is_file(), f'Missing launch entry: {filename}'
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@pytest.fixture
def entry():
    return load_entry(LAUNCH_FILE.name)


def launch_actions(entry, **overrides):
    context = LaunchContext()
    context.launch_configurations.update(overrides)
    for action in entry.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
        elif isinstance(action, OpaqueFunction):
            return context, action.execute(context)
    pytest.fail('Missing launch setup action')


def as_string(value, context):
    return perform_substitutions(context, normalize_to_list_of_substitutions(value))


def on_exit(actions, node, context, code):
    event = ProcessExited(action=node, returncode=code, name='test', cmd=[], cwd=None,
                          env={}, pid=1)
    handler = next(action.event_handler for action in actions
                   if isinstance(action, RegisterEventHandler)
                   and action.event_handler.matches(event))
    return handler.handle(event, context)


def include_in(actions, filename, context):
    groups = [action for group in actions if isinstance(group, GroupAction)
              for action in group.get_sub_entities()]
    for action in [*actions, *groups]:
        if isinstance(action, IncludeLaunchDescription):
            source = action.launch_description_source
            source.get_launch_description(context)
            if Path(source.location).name == filename:
                return action
    pytest.fail(f'Missing included launch: {filename}')


def process(actions, executable):
    return next(action for action in actions if isinstance(action, Node)
                and action.node_executable == executable)


def fixed_chain_xyz(robot, root, target):
    joints = {joint.find('child').get('link'): joint for joint in robot.findall('joint')}
    xyz = [0.0, 0.0, 0.0]
    current = target
    while current != root:
        joint = joints[current]
        assert joint.get('type') == 'fixed'
        origin = joint.find('origin')
        if origin is not None:
            assert [float(v) for v in origin.get('rpy', '0 0 0').split()] == pytest.approx(
                [0.0, 0.0, 0.0])
            offset = [float(v) for v in origin.get('xyz', '0 0 0').split()]
            xyz = [a + b for a, b in zip(xyz, offset)]
        current = joint.find('parent').get('link')
    return xyz


def test_launch_defaults(entry):
    context, actions = launch_actions(entry)
    assert context.launch_configurations['model'] == 'go2'
    assert context.launch_configurations['mapping_mode'] == 'lio'
    assert context.launch_configurations['use_sim_time'] == 'true'
    assert Path(context.launch_configurations['world']).parts[-3:] == (
        'worlds', 'indoor', 'indoor.world')
    gazebo = include_in(actions, 'gazebo.launch.py', context)
    assert as_string(dict(gazebo.launch_arguments)['gui'], context) == 'true'
    assert as_string(dict(gazebo.launch_arguments).get('pause', 'false'), context) == 'true'


def test_standalone_sim_runs_rviz_but_no_slam():
    context, actions = launch_actions(load_entry('sim.launch.py'), gui='false')
    assert 'mapping_mode' not in context.launch_configurations
    assert 'lio_config' not in context.launch_configurations
    include_in(actions, 'gazebo.launch.py', context)
    spawned = on_exit(actions, process(actions, 'spawn_entity.py'), context, 0)
    configured = on_exit(actions, process(spawned, 'spawner'), context, 0)
    activator = process(configured, 'activate_sim_controllers')
    ready = on_exit(actions, activator, context, 0)
    executables = {action.node_executable for action in [*actions, *ready]
                   if isinstance(action, Node)}
    assert executables.isdisjoint({'lio_node', 'pgo_node'})
    rviz = process(ready, 'rviz2')
    config = yaml.safe_load(Path(as_string(rviz.cmd[2], context)).read_text())
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'livox'
    assert any(display['Class'] == 'rviz_default_plugins/RobotModel'
               for display in manager['Displays'])
    assert not any(display.get('Topic', {}).get('Value') == '/livox/lidar'
                   for display in manager['Displays'])


@pytest.mark.parametrize('mode', ['lio', 'pgo'])
def test_standalone_slam_only_runs_requested_algorithms(mode, tmp_path):
    context, actions = launch_actions(load_entry('slam.launch.py'), mapping_mode=mode,
                                      gtsam_lib_dir=str(tmp_path))
    assert set(context.launch_configurations).isdisjoint({'model', 'world', 'gui', 'rviz'})
    nodes = [action for action in actions if isinstance(action, Node)]
    assert len(nodes) == len(actions)
    assert [node.node_executable for node in nodes] == (
        ['lio_node', 'pgo_node'] if mode == 'pgo' else ['lio_node'])
    lio_config = yaml.safe_load(Path(context.launch_configurations['lio_config']).read_text())
    assert lio_config['lidar_topic'] == '/livox/lidar'


def test_standalone_lio_does_not_resolve_pgo_package(tmp_path, monkeypatch):
    share = tmp_path / 'share'
    index = share / 'ament_index/resource_index/packages'
    index.mkdir(parents=True)
    (index / 'bringup').touch()
    installed_share = get_package_share_directory('bringup')
    (share / 'bringup').symlink_to(installed_share, target_is_directory=True)
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path))

    _, actions = launch_actions(load_entry('slam.launch.py'))
    assert [node.node_executable for node in actions] == ['lio_node']


def test_rviz_config_override_is_validated_only_when_enabled(tmp_path):
    entry = load_entry('sim.launch.py')
    config = tmp_path / 'custom.rviz'
    with pytest.raises(RuntimeError, match='rviz_config'):
        launch_actions(entry, rviz_config=str(config))
    context, actions = launch_actions(entry, rviz='false', rviz_config=str(config))
    spawned = on_exit(actions, process(actions, 'spawn_entity.py'), context, 0)
    configured = on_exit(actions, process(spawned, 'spawner'), context, 0)
    ready = on_exit(actions, process(configured, 'activate_sim_controllers'), context, 0)
    assert all(not isinstance(action, Node) or action.node_executable != 'rviz2'
               for action in ready)


def test_gazebo_defaults_to_champ_clock_config(entry):
    context, actions = launch_actions(entry)
    gazebo = include_in(actions, 'gazebo.launch.py', context)
    config = Path(as_string(dict(gazebo.launch_arguments).get('params_file', ''), context))
    assert config == Path(get_package_share_directory('champ_gazebo')) / 'config/gazebo.yaml'
    assert yaml.safe_load(config.read_text())['gazebo']['ros__parameters']['publish_rate'] == 200.0


def test_gazebo_params_file_can_be_overridden(entry, tmp_path):
    config = tmp_path / 'gazebo.yaml'
    config.write_text('gazebo: {ros__parameters: {publish_rate: 100.0}}\n')
    context, actions = launch_actions(entry, params_file=str(config))
    gazebo = include_in(actions, 'gazebo.launch.py', context)
    assert as_string(dict(gazebo.launch_arguments).get('params_file', ''), context) == str(config)


def included_launch_names(actions, context):
    groups = [action for group in actions if isinstance(group, GroupAction)
              for action in group.get_sub_entities()]
    names = set()
    for action in [*actions, *groups]:
        if isinstance(action, IncludeLaunchDescription):
            source = action.launch_description_source
            source.get_launch_description(context)
            names.add(Path(source.location).name)
    return names


def test_go2_uses_rl_control_chain(entry):
    context, actions = launch_actions(entry, model='go2', gui='false', rviz='false')
    assert 'bringup.launch.py' not in included_launch_names(actions, context)
    executables = {action.node_executable for action in actions if isinstance(action, Node)}
    assert {'robot_state_publisher', 'ground_truth_tf', 'control_input_adapter'} <= executables

    spawn = process(actions, 'spawn_entity.py')
    deferred = on_exit(actions, spawn, context, 0)
    spawner = process(deferred, 'spawner')
    spawner_args = [as_string(part, context) for part in spawner.cmd[1:]]
    assert {'joint_state_broadcaster', 'rl_quadruped_controller'} <= set(spawner_args)
    assert 'joint_group_effort_controller' not in spawner_args
    config_path = Path(spawner_args[spawner_args.index('--param-file') + 1])
    assert config_path.name == 'rl_controller.yaml'
    config = yaml.safe_load(config_path.read_text())
    manager = config['controller_manager']['ros__parameters']
    assert manager['update_rate'] == 200
    assert {'joint_state_broadcaster', 'rl_quadruped_controller'} <= manager.keys()
    controller = config['rl_quadruped_controller']['ros__parameters']
    assert controller['base_name'] == 'base_link'
    assert controller['imu_name'] == 'imu_sensor'
    assert controller['feet_names'] == ['lf_foot_link', 'rf_foot_link',
                                        'lh_foot_link', 'rh_foot_link']
    assert len(controller['joints']) == 12 and controller['joints'][0] == 'lf_hip_joint'
    assert controller['command_interfaces'] == ['effort', 'position', 'velocity', 'kp', 'kd']

    description = xacro.process_file(
        str(Path(get_package_share_directory('bringup')) / 'urdf/go2_mid360.urdf.xacro'),
        mappings={'controller_config': str(config_path)}).toxml()
    # gazebo_ros2_control injects the URDF as one --param override rule; the
    # rcl parser treats commas and colon-space as rule separators.
    assert ',' not in description and ': ' not in description
    robot = ET.fromstring(description)
    assert robot.get('name') == 'go2'
    links = {link.get('name') for link in robot.findall('link')}
    assert {'base_link', 'mid360_mount', 'livox', 'livox_imu',
            'lf_foot_link', 'rf_foot_link', 'lh_foot_link', 'rh_foot_link'} <= links
    system, = robot.findall('ros2_control')
    assert system.get('name') == 'Go2System'
    assert system.findtext('hardware/plugin') == 'go2_gazebo_hardware/Go2GazeboSystem'
    joints = {joint.get('name'): joint for joint in system.findall('joint')}
    assert len(joints) == 12
    for joint in joints.values():
        assert {item.get('name') for item in joint.findall('command_interface')} == {
            'position', 'velocity', 'effort', 'kp', 'kd'}
        assert {item.get('name') for item in joint.findall('state_interface')} == {
            'position', 'velocity', 'effort'}
    sensors = {sensor.get('name'): sensor for sensor in system.findall('sensor')}
    assert set(sensors) == {'imu_sensor', 'foot_force'}
    assert {item.get('name') for item in sensors['foot_force'].findall('state_interface')} == {
        'FL', 'FR', 'RL', 'RR'}
    for leg, leg_name in {'lf': 'FL', 'rf': 'FR', 'lh': 'RL', 'rh': 'RR'}.items():
        contact = robot.find(f'gazebo[@reference="{leg}_foot_link"]/sensor[@type="contact"]')
        assert contact is not None and contact.get('name') == f'{leg_name}_foot_contact'
        assert robot.find(
            f'gazebo[@reference="{leg}_foot_joint"]/disableFixedJointLumping') is not None
    plugin = robot.find('./gazebo/plugin[@filename="libgazebo_ros2_control.so"]')
    assert Path(plugin.findtext('parameters')).resolve() == config_path.resolve()

    with pytest.raises(RuntimeError, match='spawn'):
        on_exit(actions, spawn, context, 2)
    configured = on_exit(actions, spawner, context, 0)
    ready = on_exit(actions, process(configured, 'activate_sim_controllers'), context, 0)
    assert not any(action.node_executable == 'contact_sensor'
                   for action in ready if isinstance(action, Node))


def test_go2w_keeps_champ_control_chain(entry):
    context, actions = launch_actions(entry, model='go2w', gui='false', rviz='false')
    champ = include_in(actions, 'bringup.launch.py', context)
    args = {name: as_string(value, context) for name, value in champ.launch_arguments}
    assert args['base_link_frame'] == 'base'
    assert args['rviz'] == 'false'
    assert args['use_sim_time'] == 'true'
    for name in ('joints_map_path', 'links_map_path', 'gait_config_path'):
        assert Path(args[name]).is_file()

    controllers = ['joint_state_broadcaster', 'joint_group_effort_controller',
                   'joint_group_velocity_controller']
    robot = ET.fromstring(xacro.process_file(args['description_path']).toxml())
    assert robot.get('name') == 'go2w'
    links = {link.get('name'): link for link in robot.findall('link')}
    assert {'base', 'mid360_mount', 'livox', 'livox_imu'} <= links.keys()
    # Neither reference in the independent SLAM TF chain is a robot link.
    assert {'lidar', 'body'}.isdisjoint(links)
    for link_name in ('mid360_mount', 'livox'):
        assert links[link_name].find('inertial') is None
        assert links[link_name].find('collision') is None
    assert fixed_chain_xyz(robot, 'base', 'mid360_mount') == pytest.approx([0.221, 0.0, 0.0928])
    assert fixed_chain_xyz(robot, 'base', 'livox') == pytest.approx([0.221, 0.0, 0.1418])
    ray, = robot.findall('.//sensor[@name="livox"]')
    assert float(ray.findtext('update_rate')) == 10
    plugin = ray.find('plugin[@filename="libmid360_plugin.so"]')
    assert int(plugin.findtext('samples')) == 4000
    assert int(plugin.findtext('downsample')) == 1
    assert float(plugin.findtext('ray/range/max')) == 30.0
    assert float(plugin.findtext('ray/noise/stddev')) == 0.01
    assert plugin.findtext('topic') == '/livox/lidar'
    assert Path(plugin.findtext('csv_file_name')).is_file()
    mesh = links['livox'].find('visual/geometry/mesh').get('filename')
    assert Path(mesh.removeprefix('file://')).is_file()
    assert fixed_chain_xyz(robot, 'livox', 'livox_imu') == pytest.approx(
        [0.011, 0.02329, -0.04412])
    imu, = robot.findall('.//sensor[@name="livox_imu_sensor"]')
    assert imu.findtext('plugin/ros/remapping') == '~/out:=/livox/imu'
    plugins = robot.findall('./gazebo/plugin[@filename="libgazebo_ros2_control.so"]')
    config = yaml.safe_load(Path(plugins[0].findtext('parameters')).read_text())
    assert set(controllers) <= config['controller_manager']['ros__parameters'].keys()
    spawn = process(actions, 'spawn_entity.py')
    deferred = on_exit(actions, spawn, context, 0)
    spawner = process(deferred, 'spawner')
    spawner_args = [as_string(part, context) for part in spawner.cmd[1:]]
    assert set(controllers) <= set(spawner_args)
    with pytest.raises(RuntimeError, match='spawn'):
        on_exit(actions, spawn, context, 2)
    configured = on_exit(actions, spawner, context, 0)
    ready = on_exit(actions, process(configured, 'activate_sim_controllers'), context, 0)
    assert not any(action.node_executable == 'contact_sensor'
                   for action in ready if isinstance(action, Node))


@pytest.mark.parametrize('acceleration,angular_rate', [(0.0, 0.0), (9.81, 1.0)])
def test_waits_for_a_full_stable_imu_window_after_motion(acceleration, angular_rate):
    script = LAUNCH_FILE.parents[1] / 'scripts/activate_sim_controllers'
    loader = SourceFileLoader('controller_activation', str(script))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    helper = importlib.util.module_from_spec(spec)
    loader.exec_module(helper)
    window = helper.StationaryImu()
    sample = Imu()
    for i in range(51):
        sample.header.stamp.nanosec = i * 10**7
        sample.linear_acceleration.z = acceleration
        sample.angular_velocity.x = angular_rate
        assert not window.observe(sample)
    for i in range(51, 102):
        sample.header.stamp.sec, sample.header.stamp.nanosec = divmod(i * 10**7, 10**9)
        # The standing Gazebo controller introduces oscillation without net motion.
        direction = 1 if i % 2 else -1
        sample.linear_acceleration.z = 9.81 + 3.0 * direction
        sample.angular_velocity.x = 0.1 * direction
        assert window.observe(sample) == (i == 101)


def test_spawn_accepts_negative_scientific_notation(entry):
    context, actions = launch_actions(entry, world_init_x='-1e-3')
    spawn = process(actions, 'spawn_entity.py')
    assert '-x=-1e-3' in [as_string(part, context) for part in spawn.cmd[1:]]


def test_spawn_timeout_fails_and_is_cancelled_on_exit(entry, monkeypatch):
    context, actions = launch_actions(entry)
    timeout = next(action for action in actions if isinstance(action, TimerAction))
    with pytest.raises(RuntimeError, match='spawn_entity.*timed out'):
        timeout.actions[0].execute(context)
    cancelled = []
    monkeypatch.setattr(timeout, 'cancel', lambda: cancelled.append(True))
    spawn = process(actions, 'spawn_entity.py')
    on_exit(actions, spawn, context, 0)
    assert cancelled == [True]


@pytest.mark.parametrize('mode,gui,rviz', [
    ('lio', 'false', 'false'), ('lio', 'true', 'false'),
    ('pgo', 'false', 'true'), ('pgo', 'true', 'true'),
])
def test_visualization_and_single_lio(entry, mode, gui, rviz, tmp_path, monkeypatch):
    gtsam = str(tmp_path if mode == 'pgo' else tmp_path / 'not-required')
    monkeypatch.setenv('LD_LIBRARY_PATH', '/existing/lib')
    context, actions = launch_actions(entry, model='go2w', mapping_mode=mode, gui=gui, rviz=rviz,
                                      gtsam_lib_dir=gtsam)
    gazebo = include_in(actions, 'gazebo.launch.py', context)
    assert as_string(dict(gazebo.launch_arguments)['gui'], context) == gui
    deferred = on_exit(actions, process(actions, 'spawn_entity.py'), context, 0)
    configured = on_exit(actions, process(deferred, 'spawner'), context, 0)
    activator = process(configured, 'activate_sim_controllers')
    assert not any(isinstance(action, Node) and action.node_executable in
                   {'lio_node', 'pgo_node'} for action in [*actions, *deferred, *configured])
    with pytest.raises(RuntimeError, match='activate_sim_controllers'):
        on_exit(actions, activator, context, 1)
    started = on_exit(actions, activator, context, 0)
    executables = [action.node_executable for action in started if isinstance(action, Node)]
    assert executables.count('lio_node') == 1
    assert executables.count('pgo_node') == (mode == 'pgo')
    assert executables.count('rviz2') == (rviz == 'true')
    high_level = [action for action in started if isinstance(action, IncludeLaunchDescription)]
    assert len(high_level) == (gui == 'true')
    if mode == 'pgo':
        backend = process(started, 'pgo_node')
        env = {as_string(key, context): as_string(value, context)
               for key, value in backend.additional_env}
        assert env['LD_LIBRARY_PATH'] == f'{gtsam}:/existing/lib'
        assert not process(started, 'lio_node').additional_env
    if rviz == 'true':
        assert Path(as_string(process(started, 'rviz2').cmd[2], context)).name == f'{mode}.rviz'
    with pytest.raises(RuntimeError, match='controller spawner'):
        on_exit(actions, process(deferred, 'spawner'), context, 1)


@pytest.mark.parametrize('name,value', [
    ('model', 'invalid'), ('mapping_mode', 'invalid'), ('world', '/missing.world'),
    ('lio_config', '/missing.yaml'), ('params_file', '/missing-gazebo-params.yaml'),
    ('world_init_heading', 'NaN'),
])
def test_invalid_inputs_fail_before_starting(entry, name, value):
    with pytest.raises((ValueError, RuntimeError), match=name):
        launch_actions(entry, **{name: value})


def test_missing_model_fails_before_starting(entry, tmp_path):
    world = tmp_path / 'invalid.world'
    world.write_text('''<sdf version="1.6"><world name="test">
        <include><uri>model://missing_test_room</uri></include>
        </world></sdf>''')
    with pytest.raises(RuntimeError, match='missing_test_room'):
        launch_actions(entry, world=str(world))


def test_rejects_incompatible_physics_before_starting(entry, tmp_path):
    world = tmp_path / 'bullet.world'
    world.write_text('''<sdf version="1.6"><world name="test">
        <physics name="physics" type="bullet"/>
        </world></sdf>''')
    with pytest.raises(RuntimeError, match='MID360 requires ODE'):
        launch_actions(entry, world=str(world))


def test_missing_absolute_mesh_fails_before_starting(entry, tmp_path):
    world = tmp_path / 'missing_mesh.world'
    world.write_text(f'''<sdf version="1.6"><world name="test">
        <model name="obstacle"><link name="body"><visual name="mesh"><geometry>
        <mesh><uri>file://{tmp_path}/missing.dae</uri></mesh>
        </geometry></visual></link></model></world></sdf>''')
    with pytest.raises(RuntimeError, match='missing resource .*missing.dae'):
        launch_actions(entry, world=str(world))


def test_uses_models_from_existing_search_path(entry, tmp_path, monkeypatch):
    model_dir = tmp_path / 'models/test_room'
    model_dir.mkdir(parents=True)
    (model_dir / 'model.config').write_text('''<model><name>test_room</name>
        <version>1.0</version><sdf version="1.6">model.sdf</sdf></model>''')
    (model_dir / 'model.sdf').write_text('''<sdf version="1.6"><model name="test_room">
        <static>true</static><link name="base"/></model></sdf>''')
    world = tmp_path / 'external.world'
    world.write_text('''<sdf version="1.6"><world name="test">
        <include><uri>model://test_room</uri></include></world></sdf>''')
    monkeypatch.setenv('GAZEBO_MODEL_PATH', str(model_dir.parent), prepend=':')
    context, actions = launch_actions(entry, world=str(world))
    gazebo = include_in(actions, 'gazebo.launch.py', context)
    assert as_string(dict(gazebo.launch_arguments)['world'], context) == str(world)
