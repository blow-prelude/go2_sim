import os
from pathlib import Path
import signal
import socket
from struct import unpack_from
import subprocess
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from livox_ros_driver2.msg import CustomMsg
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import PointCloud2
import xacro


def lidar_sdf(tmp_path, csv):
    macro = Path(get_package_share_directory('mid360_simulation')) / 'urdf/mid360.xacro'
    urdf = tmp_path / 'sensor.xacro'
    urdf.write_text(f'''<robot name="fixture" xmlns:xacro="http://ros.org/wiki/xacro">
      <xacro:include filename="{macro}"/>
      <xacro:mid360 name="livox" parent="base" mass="0" collision="false">
        <origin xyz="0 0 0" rpy="0 0 0"/>
      </xacro:mid360>
    </robot>''')
    robot = ET.fromstring(xacro.process_file(str(urdf)).toxml())
    sensor = robot.find('.//sensor[@type="ray"]')
    sensor.find('plugin/samples').text = '2'
    sensor.find('plugin/csv_file_name').text = str(csv)
    return ET.tostring(sensor, encoding='unicode')


@pytest.fixture
def clouds(tmp_path, monkeypatch):
    # One ray hits the box and one misses. Neither CSV index is a timestamp.
    csv = tmp_path / 'pattern.csv'
    csv.write_text('index,azimuth,zenith\n37,0,90\n38,180,90\n')
    world = tmp_path / 'sensor.world'
    world.write_text(f'''<sdf version="1.6"><world name="sensor_test">
      <model name="sensor"><static>true</static><link name="base">
        {lidar_sdf(tmp_path, csv)}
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
    point_clouds, custom_clouds = {}, {}

    def stamp(msg):
        return msg.header.stamp.sec, msg.header.stamp.nanosec

    node.create_subscription(PointCloud2, '/livox/lidar',
                             lambda msg: point_clouds.update({stamp(msg): msg}), 10)
    node.create_subscription(CustomMsg, '/livox/lidar_custom',
                             lambda msg: custom_clouds.update({stamp(msg): msg}), 10)
    log_path = tmp_path / 'gzserver.log'
    try:
        with log_path.open('w') as log, subprocess.Popen(
            ['gzserver', str(world), '-s', 'libgazebo_ros_init.so'], stdout=log, stderr=log,
        ) as server:
            try:
                deadline = time.monotonic() + 8
                while time.monotonic() < deadline and server.poll() is None:
                    executor.spin_once(timeout_sec=0.1)
                    if point_clouds.keys() & custom_clouds.keys():
                        break
                assert point_clouds, log_path.read_text()
                yield point_clouds, custom_clouds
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


def test_scan_is_published_in_both_formats(clouds):
    point_clouds, custom_clouds = clouds
    common = point_clouds.keys() & custom_clouds.keys()
    assert common, 'No paired PointCloud2 and CustomMsg arrived'
    sec, nsec = stamp = max(common)
    cloud, custom = point_clouds[stamp], custom_clouds[stamp]
    assert cloud.header == custom.header
    assert cloud.header.frame_id == 'livox'
    assert cloud.width == custom.point_num == len(custom.points) == 1
    assert cloud.point_step == cloud.row_step == len(cloud.data) == 24
    assert custom.timebase == sec * 10**9 + nsec
    point = custom.points[0]
    assert point.offset_time == 0
    assert point.line < 4 and (point.tag & 0x30) in (0, 0x10)
    x, y, z, intensity, timestamp = unpack_from('<ffffd', cloud.data)
    assert (x, y, z) == pytest.approx((point.x, point.y, point.z))
    assert x == pytest.approx(1.5)
    assert intensity == point.reflectivity
    assert timestamp == pytest.approx(sec + nsec * 1e-9)


def test_pointcloud2_uses_snapshot_time(clouds):
    point_clouds, _ = clouds
    sec, nsec = stamp = max(point_clouds)
    cloud = point_clouds[stamp]
    assert cloud.width > 0
    timestamp = unpack_from('<d', cloud.data, 16)[0]
    assert timestamp == pytest.approx(sec + nsec * 1e-9)
