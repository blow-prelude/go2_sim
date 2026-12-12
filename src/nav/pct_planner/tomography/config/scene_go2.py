from .scene import ScenePCD, SceneMap, SceneTrav


class SceneGo2():
    """Unitree Go2 室内场景参数。

    ground_h 为 None 时由点云最小高度自动确定，适用于 PGO 导出的任意地图。
    """

    pcd = ScenePCD()
    pcd.file_name = 'go2.pcd'

    map = SceneMap()
    map.resolution = 0.10
    map.ground_h = None
    map.slice_dh = 0.5

    trav = SceneTrav()
    trav.kernel_size = 7
    trav.interval_min = 0.50
    trav.interval_free = 0.70
    trav.slope_max = 0.40
    trav.step_max = 0.15
    trav.standable_ratio = 0.20
    trav.cost_barrier = 50.0
    trav.safe_margin = 0.35
    trav.inflation = 0.2
