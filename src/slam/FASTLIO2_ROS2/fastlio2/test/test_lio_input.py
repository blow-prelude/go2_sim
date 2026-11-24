import signal
import subprocess
import time
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from builtin_interfaces.msg import Time
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
import yaml


@pytest.fixture
def launch_lio(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID', '173')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    share = Path(get_package_share_directory('fastlio2'))
    config = yaml.safe_load((share / 'config/lio.yaml').read_text())
    config['lidar_filter_num'] = 1
    config_path = tmp_path / 'lio.yaml'
    config_path.write_text(yaml.safe_dump(config))
    executable = Path(get_package_prefix('fastlio2')) / 'lib/fastlio2/lio_node'
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('check_lio_input', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    log_path = tmp_path / 'lio.log'
    try:
        with log_path.open('w') as log, subprocess.Popen([
            str(executable), '--ros-args', '-p', f'config_path:={config_path}',
            '-p', 'imu_acc_scale:=1.0',
        ], stdout=log, stderr=log) as process:
            try:
                yield node, executor, process, log_path
            finally:
                if process.poll() is None:
                    process.send_signal(signal.SIGINT)
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)


def stamp(milliseconds):
    return Time(sec=milliseconds // 1000, nanosec=(milliseconds % 1000) * 10**6)


def feed_scans(launch_lio, imu_qos, send_rejected_scan=False, last_imu_rate=0.0):
    node, executor, process, log_path = launch_lio
    imu_pub = node.create_publisher(Imu, '/livox/imu', imu_qos)
    cloud_pub = node.create_publisher(CustomMsg, '/livox/lidar', 10)
    odometry = []
    node.create_subscription(Odometry, '/lio_odom', odometry.append, 10)
    deadline = time.monotonic() + 5
    while not (cloud_pub.get_subscription_count() and node.count_publishers('/lio_odom')
               and node.get_subscriptions_info_by_topic('/livox/imu')):
        assert process.poll() is None and time.monotonic() < deadline, log_path.read_text()
        executor.spin_once(timeout_sec=0.05)

    # A vertical plane leaves vertical motion unobservable to the LiDAR. Stationary
    # IMU data in SI units therefore exposes a wrong acceleration multiplier.
    scan = CustomMsg(points=[CustomPoint(x=2.0, y=y / 5, z=z / 5)
                             for y in range(-6, 7) for z in range(-6, 7)])
    scan.point_num = len(scan.points)
    rejected = CustomMsg(points=[CustomPoint(x=2.0, line=5)], point_num=1)
    imu = Imu()
    imu.linear_acceleration.z = 9.81
    for end in range(1100, 3100, 100):
        for t in range(end - 90, end + 10, 10):
            imu.header.stamp = stamp(t)
            imu.angular_velocity.x = last_imu_rate if t == 3000 else 0.0
            imu_pub.publish(imu)
        cloud = rejected if send_rejected_scan and end == 2000 else scan
        cloud.header.stamp = stamp(end)
        cloud.timebase = end * 10**6
        cloud_pub.publish(cloud)
        until = time.monotonic() + 0.06
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=0.01)
        assert process.poll() is None, log_path.read_text()

    assert odometry, log_path.read_text()
    return odometry


def test_accepts_best_effort_imu(launch_lio):
    odometry = feed_scans(launch_lio, qos_profile_sensor_data)
    assert odometry[-1].header.stamp.sec >= 2


def test_uses_simulation_acceleration_in_si_units(launch_lio):
    odometry = feed_scans(launch_lio, 10)
    assert abs(odometry[-1].pose.pose.position.z) < 0.02
    assert abs(odometry[-1].twist.twist.linear.z) < 0.02


def test_rejects_empty_filtered_cloud_without_publishing(launch_lio):
    odometry = feed_scans(launch_lio, 10, send_rejected_scan=True)
    times = [msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 for msg in odometry]
    assert min(times) < 2.0 < max(times)
    assert all(abs(t - 2.0) > 1e-6 for t in times)


def test_propagates_with_imu_at_the_snapshot_time(launch_lio):
    odometry = feed_scans(launch_lio, 10, last_imu_rate=20.0)
    assert odometry[-1].header.stamp == stamp(3000)
    # The angular rate rises from 0 to 20 rad/s in the final 10 ms. The
    # test plane is normal to the rotation axis, leaving that rotation unobserved.
    assert odometry[-1].pose.pose.orientation.x == pytest.approx(0.05, abs=0.01)
