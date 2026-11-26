import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET

from launch import LaunchContext
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters, normalize_parameters
import pytest
from rclpy.utilities import remove_ros_args
import xacro


PACKAGE_DIR = Path(__file__).resolve().parents[1]


@pytest.fixture(scope='module')
def robot():
    description = xacro.process_file(
        str(PACKAGE_DIR / 'urdf' / 'go2w_description.urdf.xacro'))
    return ET.fromstring(description.toxml())


def test_bare_robot_does_not_include_mid360(robot):
    links = {link.get('name') for link in robot.findall('link')}
    assert {'base', 'body', 'lidar'} <= links
    assert {'mid360_mount', 'livox', 'livox_imu'}.isdisjoint(links)
    assert robot.find('.//plugin[@filename="libmid360_plugin.so"]') is None


@pytest.mark.parametrize('name, xyz, rpy', [
    ('imu', [-0.02557, 0, 0.04232], [0, 0, 0]),
    ('lidar', [0.28945, 0, -0.046825], [3.141592653589793, 2.8782, 0]),
    ('camera', [0.325, 0, 0.043], [0, 0, 0]),
])
def test_original_sensor_mounts_are_unchanged(robot, name, xyz, rpy):
    assert robot.find(f"link[@name='{name}']") is not None
    assert robot.find(f"gazebo[@reference='{name}']/sensor") is not None
    joint = robot.find(f"joint[@name='{name}_joint']")
    assert joint.find('parent').get('link') == 'body'
    origin = joint.find('origin')
    assert [float(v) for v in origin.get('xyz').split()] == pytest.approx(xyz)
    assert [float(v) for v in origin.get('rpy').split()] == pytest.approx(rpy)


def test_link_and_joint_names_are_unique(robot):
    for kind in ['link', 'joint']:
        names = [element.get('name') for element in robot.findall(kind)]
        assert len(names) == len(set(names))


def test_bare_description_declares_stock_plugins_but_not_mid360():
    package = ET.parse(PACKAGE_DIR / 'package.xml')
    dependencies = {dep.text for dep in package.findall('exec_depend')}
    assert {'xacro', 'gazebo_plugins'} <= dependencies
    assert 'mid360_simulation' not in dependencies


def test_gazebo_control_can_parse_robot_description():
    description = xacro.process_file(
        str(PACKAGE_DIR / 'urdf' / 'go2w_description.urdf.xacro')).toxml()
    assert remove_ros_args([
        'gazebo_ros2_control', '--ros-args', '--param',
        'robot_description:=' + description]) == ['gazebo_ros2_control']


@pytest.mark.parametrize('filename', ['gazebo.launch.py', 'go2w_rviz.launch.py'])
def test_launch_passes_robot_description_as_string(filename, monkeypatch):
    spec = importlib.util.spec_from_file_location(
        'go2w_test_launch', PACKAGE_DIR / 'launch' / filename)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    descriptions = []

    def capture_node(**kwargs):
        descriptions.extend(
            param for param in kwargs.get('parameters', [])
            if isinstance(param, dict) and 'robot_description' in param)
        return Node(**kwargs)

    monkeypatch.setattr(module, 'Node', capture_node)
    module.generate_launch_description()
    assert len(descriptions) == 1
    parameters = evaluate_parameters(LaunchContext(), normalize_parameters(descriptions))
    description = parameters[0]['robot_description']
    assert isinstance(description, str)
    assert ET.fromstring(description).find("link[@name='body']") is not None
