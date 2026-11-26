import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from livox_ros_driver2.msg import CustomMsg
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
import xacro


def expand_lidar(tmp_path, options=''):
    macro = Path(get_package_share_directory('mid360_simulation')) / 'urdf/mid360.xacro'
    urdf = tmp_path / 'sensor.xacro'
    urdf.write_text(f'''<robot name="fixture" xmlns:xacro="http://ros.org/wiki/xacro">
      <xacro:include filename="{macro}"/>
      <xacro:mid360 name="livox" parent="base" mass="0" collision="false" {options}>
        <origin xyz="0 0 0" rpy="0 0 0"/>
      </xacro:mid360>
    </robot>''')
    return ET.fromstring(xacro.process_file(str(urdf)).toxml())


@pytest.mark.parametrize('param,value', [('update_rate', 0), ('samples', -1), ('downsample', 0)])
def test_lidar_rejects_invalid_scan_settings(tmp_path, param, value):
    with pytest.raises(xacro.XacroException, match=f'MID360 {param}'):
        expand_lidar(tmp_path, f'{param}="{value}"')


def lidar_sdf(tmp_path, csv, noise_stddev):
    robot = expand_lidar(tmp_path, f'samples="2" noise_stddev="{noise_stddev}"')
    sensor = robot.find('.//sensor[@type="ray"]')
    sensor.find('plugin/csv_file_name').text = str(csv)
    return ET.tostring(sensor, encoding='unicode')


@pytest.fixture
def clouds(tmp_path, monkeypatch, request):
    noise_stddev = getattr(request, 'param', 0.0)
    frame_count = 5 if noise_stddev else 3
    # One ray hits the box and one misses. Neither CSV index is a timestamp.
    csv = tmp_path / 'pattern.csv'
    csv.write_text('index,azimuth,zenith\n37,0,90\n38,180,90\n')
    world = tmp_path / 'sensor.world'
    world.write_text(f'''<sdf version="1.6"><world name="sensor_test">
      <model name="sensor"><static>true</static><link name="base">
        {lidar_sdf(tmp_path, csv, noise_stddev)}
      </link></model>
      <model name="target"><static>true</static><pose>2 0 0 0 0 0</pose><link name="base">
        <collision name="box"><geometry><box><size>1 1 1</size></box></geometry></collision>
      </link></model>
    </world></sdf>''')

    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        master_port = sock.getsockname()[1]
    monkeypatch.setenv('GAZEBO_MASTER_URI', f'http://127.0.0.1:{master_port}')
    monkeypatch.setenv('GAZEBO_MODEL_DATABASE_URI', '')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_DOMAIN_ID', '172')
    plugin_dir = os.path.join(get_package_prefix('mid360_simulation'), 'lib')
    monkeypatch.setenv('GAZEBO_PLUGIN_PATH', plugin_dir, prepend=os.pathsep)

    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('check_mid360', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    custom_clouds = []
    node.create_subscription(CustomMsg, '/livox/lidar', custom_clouds.append, 10)
    log_path = tmp_path / 'gzserver.log'
    try:
        with log_path.open('w') as log, subprocess.Popen(
            ['gzserver', str(world), '-s', 'libgazebo_ros_init.so'], stdout=log, stderr=log,
        ) as server:
            try:
                deadline = time.monotonic() + 8
                while time.monotonic() < deadline and server.poll() is None:
                    executor.spin_once(timeout_sec=0.1)
                    if len(custom_clouds) >= frame_count:
                        break
                assert len(custom_clouds) >= frame_count, log_path.read_text()
                yield custom_clouds, node.count_publishers('/livox/lidar_custom')
            finally:
                if server.poll() is None:
                    server.send_signal(signal.SIGINT)
                    try:
                        server.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        server.kill()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def test_livox_lidar_publishes_custommsg_without_suffixed_topic(clouds):
    custom_clouds, suffixed_publishers = clouds
    assert suffixed_publishers == 0
    for cloud in custom_clouds:
        assert cloud.header.frame_id == 'livox'
        stamp = cloud.header.stamp
        assert cloud.timebase == stamp.sec * 10**9 + stamp.nanosec
        assert cloud.point_num == len(cloud.points) == 1
        point = cloud.points[0]
        assert point.offset_time == 0
        assert point.line < 4 and (point.tag & 0x30) in (0, 0x10)
        assert (point.x, point.y, point.z) == pytest.approx((1.5, 0.0, 0.0))
        assert point.reflectivity == 100


@pytest.mark.parametrize('clouds', [0.01], indirect=True)
def test_configured_noise_applies_to_custommsg(clouds):
    custom_clouds, _ = clouds
    coordinates = []
    for cloud in custom_clouds:
        assert cloud.point_num == len(cloud.points) == 1
        x = cloud.points[0].x
        assert x == pytest.approx(1.5, abs=0.06)
        coordinates.append(x)
    assert max(coordinates) - min(coordinates) > 1e-6
