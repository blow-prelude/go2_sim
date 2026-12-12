#!/usr/bin/env python3
"""PCT Planner 交互式 ROS 2 节点（go2_sim_ws 适配版）。

工作流程：
  1. 读取 PCD（默认 data/maps 下最新的 PGO 地图），按场景参数生成或复用 tomogram；
  2. 发布 /global_points 与 /tomogram 供 RViz2 显示；
  3. 订阅 /clicked_point：点击一次即为终点，起点取机器人当前位姿（TF map -> body）；
  4. 发布 /pct_path（nav_msgs/Path）与 /pct_marker（起点 / 终点 / 路径）。

用法：
  source /opt/ros/humble/setup.bash
  python3 scripts/pct_planner_node.py --pcd <map.pcd> [--regen-tomo]
  无定位时用 --manual-start 恢复「两次点击分别选起点 / 终点」的方式。
"""

import argparse
import ctypes
import importlib.util
import pickle
import sys
from pathlib import Path

import numpy as np

# 说明：pybind11 扩展在导入时需要先以 RTLD_GLOBAL 预加载 GTSAM / 平滑库，
# 否则动态链接器会去系统路径寻找同名库（本工作空间另有 GTSAM 4.3）。
_LIB_NAMES = (
    'libcommon_smoothing.so',
    'libmap_manager.so',
    'libgpmp_optimizer.so',
    'liba_star_search.so',
    'libele_planner_lib.so',
)


def _resolve_share_dir() -> Path:
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('pct_planner'))
    except Exception:
        return Path(__file__).resolve().parents[1]


def _preload_runtime(share_dir: Path) -> None:
    lib_dir = share_dir / 'planner' / 'lib'
    gtsam_lib = share_dir / '3rdparty' / 'gtsam-4.1.1' / 'install' / 'lib'
    if not (gtsam_lib / 'libgtsam.so.4').exists():
        raise RuntimeError(
            f'未找到 PCT 运行时库：{gtsam_lib}，请先执行 ./build.sh 编译 pct_planner')
    for name in ('libmetis-gtsam.so', 'libgtsam.so.4'):
        ctypes.CDLL(str(gtsam_lib / name), mode=ctypes.RTLD_GLOBAL)
    for name in _LIB_NAMES:
        path = lib_dir / name
        if path.exists():
            ctypes.CDLL(str(path), mode=ctypes.RTLD_GLOBAL)


SHARE_DIR = _resolve_share_dir()
_preload_runtime(SHARE_DIR)

for _sub in ('planner', 'planner/scripts', 'tomography/scripts'):
    _path = str(SHARE_DIR / _sub)
    if _path not in sys.path:
        sys.path.insert(0, _path)


def _load_config_package(package_dir: Path, module_name: str):
    """tomography/config 与 planner/config 同名，需以唯一模块名分别加载。"""
    spec = importlib.util.spec_from_file_location(module_name, package_dir / '__init__.py')
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    spec.loader.exec_module(module)
    return module


import rclpy
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import ColorRGBA
from tf2_ros import (Buffer, ConnectivityException, ExtrapolationException,
                     LookupException, TransformListener)
from visualization_msgs.msg import Marker

_TOMO_CONFIG = _load_config_package(SHARE_DIR / 'tomography' / 'config', 'pct_tomo_config')
_PLAN_CONFIG = _load_config_package(SHARE_DIR / 'planner' / 'config', 'pct_plan_config')

SCENES = {
    'Clinic': _TOMO_CONFIG.SceneClinic,
    'Building': _TOMO_CONFIG.SceneBuilding,
    'Plaza': _TOMO_CONFIG.ScenePlaza,
    'Go2': _TOMO_CONFIG.SceneGo2,
}

from tomogram import Tomogram  # noqa: E402  (需要先完成动态库预加载)
from planner_wrapper import TomogramPlanner  # noqa: E402


def make_pointcloud2(node: Node, points: np.ndarray, frame_id: str, with_intensity: bool) -> PointCloud2:
    msg = PointCloud2()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(points)
    if with_intensity:
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        msg.point_step = 16
    else:
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.point_step = 12
    msg.row_step = msg.point_step * len(points)
    msg.is_bigendian = False
    msg.is_dense = True
    msg.data = np.ascontiguousarray(points, dtype=np.float32).tobytes()
    return msg


def sphere_marker(node: Node, position, marker_id: int, color: ColorRGBA, frame_id: str) -> Marker:
    marker = Marker()
    marker.header.stamp = node.get_clock().now().to_msg()
    marker.header.frame_id = frame_id
    marker.ns = 'pct_clicks'
    marker.id = marker_id
    marker.type = Marker.SPHERE
    marker.action = Marker.ADD
    marker.pose.position.x = float(position[0])
    marker.pose.position.y = float(position[1])
    marker.pose.position.z = float(position[2])
    marker.scale.x = marker.scale.y = marker.scale.z = 0.5
    marker.color = color
    return marker


def path_marker(node: Node, trajectory: np.ndarray, frame_id: str) -> Marker:
    marker = Marker()
    marker.header.stamp = node.get_clock().now().to_msg()
    marker.header.frame_id = frame_id
    marker.ns = 'pct'
    marker.id = 0
    marker.type = Marker.LINE_STRIP
    marker.action = Marker.ADD
    marker.scale.x = 0.08
    marker.color = ColorRGBA(r=0.0, g=1.0, b=0.3, a=1.0)
    for point in trajectory:
        marker.points.append(Point(
            x=float(point[0]), y=float(point[1]), z=float(point[2])))
    return marker


def trajectory_to_path(node: Node, trajectory: np.ndarray, frame_id: str) -> PathMsg:
    msg = PathMsg()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.header.frame_id = frame_id
    for point in trajectory:
        pose = PoseStamped()
        pose.header = msg.header
        pose.pose.position.x = float(point[0])
        pose.pose.position.y = float(point[1])
        pose.pose.position.z = float(point[2])
        pose.pose.orientation.w = 1.0
        msg.poses.append(pose)
    return msg


def build_tomogram(scene_cfg, pcd_path: Path, out_path: Path, node: Node) -> dict:
    import cupy as cp
    import open3d as o3d

    try:
        device_count = cp.cuda.runtime.getDeviceCount()
    except Exception as error:
        raise RuntimeError(f'无法访问 CUDA 设备，tomogram 生成需要可用 GPU：{error}') from error
    if device_count == 0:
        raise RuntimeError('未检测到可用 CUDA 设备，tomogram 生成需要 GPU')

    node.get_logger().info(f'读取点云：{pcd_path}')
    cloud = o3d.io.read_point_cloud(str(pcd_path))
    points = np.asarray(cloud.points, dtype=np.float32)
    if points.shape[0] == 0:
        raise RuntimeError(f'点云为空：{pcd_path}')
    points = points[:, :3]

    resolution = scene_cfg.map.resolution
    slice_dh = scene_cfg.map.slice_dh
    ground_h = scene_cfg.map.ground_h
    if ground_h is None:
        ground_h = float(points[:, 2].min())

    points_max = points.max(axis=0)
    points_min = points.min(axis=0)
    points_min[2] = ground_h
    map_dim_x = int(np.ceil((points_max[0] - points_min[0]) / resolution)) + 4
    map_dim_y = int(np.ceil((points_max[1] - points_min[1]) / resolution)) + 4
    n_slice_init = max(1, int(np.ceil((points_max[2] - points_min[2]) / slice_dh)))
    center = (points_max[:2] + points_min[:2]) / 2
    slice_h0 = float(points_min[2] + slice_dh)

    node.get_logger().info(
        f'点云 {points.shape[0]} 点，栅格 {map_dim_x}x{map_dim_y}，'
        f'初始切片 {n_slice_init}，地面高度 {ground_h:.2f} m')

    tomogram = Tomogram(scene_cfg)
    tomogram.initMappingEnv(center, map_dim_x, map_dim_y, n_slice_init, slice_h0)
    layers_t, trav_gx, trav_gy, layers_g, layers_c, timing = tomogram.point2map(points)
    node.get_logger().info(
        f'Tomogram 完成：{layers_g.shape[0]} 层，'
        f'{timing["t_map"] + timing["t_trav"] + timing["t_simp"]:.1f} ms')

    data = {
        'data': np.stack((layers_t, trav_gx, trav_gy, layers_g, layers_c)).astype(np.float16),
        'resolution': resolution,
        'center': center,
        'slice_h0': slice_h0,
        'slice_dh': slice_dh,
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, 'wb') as handle:
        pickle.dump(data, handle, protocol=pickle.HIGHEST_PROTOCOL)
    node.get_logger().info(f'Tomogram 已保存：{out_path}')
    return data


class PCTPlannerNode(Node):
    def __init__(self, args):
        super().__init__('pct_planner')

        self.frame_id = args.frame_id
        self.robot_frame = args.robot_frame
        self.manual_start = args.manual_start
        self.tomogram_path = Path(args.tomogram).expanduser().resolve()
        self.pcd_path = Path(args.pcd).expanduser().resolve()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        if args.scene not in SCENES:
            raise RuntimeError(f'未知场景 {args.scene}，可选：{sorted(SCENES)}')
        scene_cfg = SCENES[args.scene]

        latched = QoSProfile(depth=1,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.pc_pub = self.create_publisher(PointCloud2, 'global_points', latched)
        self.tomo_pub = self.create_publisher(PointCloud2, 'tomogram', latched)
        self.path_pub = self.create_publisher(PathMsg, 'pct_path', 1)
        self.marker_pub = self.create_publisher(Marker, 'pct_marker', 1)

        if args.regen_tomo or not self.tomogram_path.exists():
            data = build_tomogram(scene_cfg, self.pcd_path, self.tomogram_path, self)
        else:
            self.get_logger().info(f'复用已有 tomogram：{self.tomogram_path}')
            # pickle 为本节点生成的本地缓存（上游 PCT tomogram 格式）。
            with open(self.tomogram_path, 'rb') as handle:
                data = pickle.load(handle)
        self._tomo_data = data
        raw_points = self._read_points(self.pcd_path)

        self.get_logger().info('初始化规划器 …')
        self.planner = TomogramPlanner(_PLAN_CONFIG.Config())
        self.planner.tomo_dir = str(self.tomogram_path.parent) + '/'
        self.planner.loadTomogram(self.tomogram_path.stem)

        self._publish_clouds(data, raw_points)

        self._clicks = []
        self.create_subscription(PointStamped, 'clicked_point', self._on_click, 10)

        self.get_logger().info(
            '\n'
            '══════════════════════════════════════════════\n'
            ' PCT Planner 已就绪（go2_sim_ws）\n'
            '──────────────────────────────────────────────\n'
            f' 点云     : {self.pcd_path}\n'
            f' Tomogram : {self.tomogram_path}\n'
            f' 坐标系   : {self.frame_id}（机器人位姿 {self.robot_frame}）\n'
            + (' RViz2：Publish Point → 起点（绿球）→ 终点（红球）\n'
               if self.manual_start else
               ' RViz2：Publish Point 点一次目标点即可规划\n')
            + ' 结果：/pct_path 与 /pct_marker\n'
            '══════════════════════════════════════════════'
        )

    @staticmethod
    def _read_points(pcd_path: Path) -> np.ndarray:
        import open3d as o3d
        points = np.asarray(o3d.io.read_point_cloud(str(pcd_path)).points, dtype=np.float32)
        if points.shape[0] == 0:
            raise RuntimeError(f'点云为空：{pcd_path}')
        return points[:, :3]

    def _publish_clouds(self, data: dict, raw_points: np.ndarray) -> None:
        subsampled = raw_points[::10]
        self.pc_pub.publish(make_pointcloud2(self, subsampled, self.frame_id, with_intensity=False))
        self.get_logger().info(f'已发布 {len(subsampled)} 个原始点（1/10 抽样）')

        tomogram = np.asarray(data['data'], dtype=np.float32)
        trav, elev = tomogram[0], tomogram[3]
        resolution = float(data['resolution'])
        center = np.asarray(data['center'], dtype=np.float32)
        n_slice, dim_x, dim_y = trav.shape
        off_x, off_y = dim_x // 2, dim_y // 2

        layers = []
        for idx in range(n_slice):
            height = elev[idx]
            mask = ~np.isnan(height)
            ix, iy = np.where(mask)
            if ix.size == 0:
                continue
            wx = (ix - off_x) * resolution + center[0]
            wy = (iy - off_y) * resolution + center[1]
            layers.append(np.stack((wx, wy, height[mask], trav[idx][mask]), axis=1))
        points = np.concatenate(layers, axis=0).astype(np.float32)
        self.tomo_pub.publish(make_pointcloud2(self, points, self.frame_id, with_intensity=True))
        self.get_logger().info(f'已发布 {len(points)} 个 tomogram 点（颜色为可通行代价）')

    def _z_to_slice(self, x: float, y: float, z: float) -> int:
        elev = np.asarray(self._tomo_data['data'], dtype=np.float32)[3]
        resolution = float(self._tomo_data['resolution'])
        center = np.asarray(self._tomo_data['center'], dtype=np.float32)
        n_slice, dim_x, dim_y = elev.shape

        ix = int(np.clip(int(round((x - center[0]) / resolution)) + dim_x // 2, 0, dim_x - 1))
        iy = int(np.clip(int(round((y - center[1]) / resolution)) + dim_y // 2, 0, dim_y - 1))
        heights = elev[:, ix, iy]

        best_slice, best_diff = 0, float('inf')
        for idx in range(n_slice):
            height = float(heights[idx])
            if height < -50 or height > z + 0.3:
                continue
            diff = z - height
            if diff < best_diff:
                best_slice, best_diff = idx, diff
        return best_slice

    def _robot_pose(self):
        """返回机器人在 map 帧下的 (x, y) 与 z；TF 不可用时返回 None。"""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.frame_id, self.robot_frame, Time(), Duration(seconds=0.2))
        except (LookupException, ConnectivityException, ExtrapolationException) as error:
            self.get_logger().error(
                f'无法获取机器人位姿 {self.frame_id} -> {self.robot_frame}：{error}；'
                '请确认导航栈已启动并完成重定位（或改用 --manual-start 手动选起点）')
            return None
        translation = transform.transform.translation
        return (np.array([translation.x, translation.y], dtype=np.float32),
                float(translation.z))

    def _grid_index(self, position) -> np.ndarray:
        """与 TomogramPlanner.pos2idx 一致，返回 [行, 列]。"""
        offset = (np.asarray(position, dtype=np.float64) - self.planner.center) \
            / self.planner.resolution
        idx = np.round(offset).astype(np.int64) + self.planner.offset
        return np.array([idx[1], idx[0]])

    def _inside_map(self, position) -> bool:
        row, col = self._grid_index(position)
        dim_x, dim_y = self.planner.map_dim
        return bool(0 <= row < dim_y and 0 <= col < dim_x)

    def _on_click(self, msg: PointStamped) -> None:
        goal = np.array([msg.point.x, msg.point.y], dtype=np.float32)
        goal_z = float(msg.point.z)

        if self.manual_start:
            self._clicks.append((goal, goal_z))
            if len(self._clicks) % 2 == 1:
                self.marker_pub.publish(sphere_marker(
                    self, (goal[0], goal[1], goal_z), 100,
                    ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0), self.frame_id))
                self.get_logger().info(
                    f'起点已选：({goal[0]:.2f}, {goal[1]:.2f}, z={goal_z:.2f})，请点击终点')
                return
            start, start_z = self._clicks[-2]
        else:
            pose = self._robot_pose()
            if pose is None:
                return
            start, start_z = pose
            self.marker_pub.publish(sphere_marker(
                self, (start[0], start[1], start_z), 100,
                ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0), self.frame_id))

        self.marker_pub.publish(sphere_marker(
            self, (goal[0], goal[1], goal_z), 101,
            ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0), self.frame_id))
        self.get_logger().info(
            f'起点 ({start[0]:.2f}, {start[1]:.2f}, z={start_z:.2f}) '
            f'→ 终点 ({goal[0]:.2f}, {goal[1]:.2f}, z={goal_z:.2f})')
        self._plan(start, start_z, goal, goal_z)

    def _plan(self, start, start_z, end, end_z) -> None:
        for name, position in (('起点', start), ('终点', end)):
            if not self._inside_map(position):
                self.get_logger().error(
                    f'{name} ({position[0]:.2f}, {position[1]:.2f}) 超出地图范围，无法规划')
                return
        try:
            self.planner.start_idx[0] = self._z_to_slice(float(start[0]), float(start[1]), start_z)
            self.planner.end_idx[0] = self._z_to_slice(float(end[0]), float(end[1]), end_z)
            self.get_logger().info(
                f'规划：层 {self.planner.start_idx[0]} → {self.planner.end_idx[0]}')
            trajectory = self.planner.plan(start, end)
        except Exception as error:  # A* / 优化失败不应让节点退出
            self.get_logger().error(f'规划失败：{error}')
            return

        if trajectory is None or len(trajectory) == 0:
            self.get_logger().warn('未找到可行路径，请更换起终点')
            return

        self.get_logger().info(f'规划成功：{trajectory.shape[0]} 个路径点')
        self.path_pub.publish(trajectory_to_path(self, trajectory, self.frame_id))
        self.marker_pub.publish(path_marker(self, trajectory, self.frame_id))


def main() -> None:
    parser = argparse.ArgumentParser(description='PCT Planner 交互式 ROS 2 节点')
    parser.add_argument('--pcd', required=True, help='输入点云（PGO 导出的 map.pcd）')
    parser.add_argument('--tomogram', required=True, help='tomogram pickle 输出/缓存路径')
    parser.add_argument('--scene', default='Go2', help=f'场景参数：{sorted(SCENES)}')
    parser.add_argument('--frame-id', default='map', help='点云与路径坐标系')
    parser.add_argument('--robot-frame', default='body', help='取当前位姿的机器人坐标系')
    parser.add_argument('--manual-start', action='store_true',
                        help='无定位时改用两次点击（第一次起点、第二次终点）')
    parser.add_argument('--regen-tomo', action='store_true', help='强制重新生成 tomogram')
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = PCTPlannerNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
