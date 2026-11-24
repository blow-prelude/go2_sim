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


@pytest.fixture
def entry():
    assert LAUNCH_FILE.is_file(), 'Missing unified simulation/mapping launch'
    spec = importlib.util.spec_from_file_location('sim_mapping_launch', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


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


@pytest.mark.parametrize('model,base,controllers', [
    ('go2', 'base_link', ['joint_states_controller', 'joint_group_effort_controller']),
    ('go2w', 'base', ['joint_state_broadcaster', 'joint_group_effort_controller',
                      'joint_group_velocity_controller']),
])
def test_model_description_and_controllers(entry, model, base, controllers):
    context, actions = launch_actions(entry, model=model, gui='false', rviz='false')
    champ = include_in(actions, 'bringup.launch.py', context)
    args = {name: as_string(value, context) for name, value in champ.launch_arguments}
    assert args['base_link_frame'] == base
    assert args['rviz'] == 'false'
    assert args['use_sim_time'] == 'true'
    for name in ('joints_map_path', 'links_map_path', 'gait_config_path'):
        assert Path(args[name]).is_file()

    robot = ET.fromstring(xacro.process_file(args['description_path']).toxml())
    assert robot.get('name') == model
    links = {link.get('name'): link for link in robot.findall('link')}
    assert {base, 'mid360_mount', 'livox', 'livox_imu'} <= links.keys()
    # Neither reference in the independent SLAM TF chain is a robot link.
    assert {'lidar', 'body'}.isdisjoint(links)
    for link_name in ('mid360_mount', 'livox'):
        assert links[link_name].find('inertial') is None
        assert links[link_name].find('collision') is None
    assert fixed_chain_xyz(robot, base, 'mid360_mount') == pytest.approx([0.221, 0.0, 0.0928])
    assert fixed_chain_xyz(robot, base, 'livox') == pytest.approx([0.221, 0.0, 0.1418])
    assert robot.find('.//sensor[@name="livox"]') is not None
    assert robot.find('.//sensor[@name="livox_imu_sensor"]') is not None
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
    contacts = [action for action in ready if isinstance(action, Node)
                and action.node_executable == 'contact_sensor']
    assert len(contacts) == (model == 'go2')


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
