"""仿真导航纯逻辑的测试：离墙距离、A*、平滑、对准点、预瞄点。"""

import math
import os

import numpy as np

from virtual_sim.core import OccupancyMap, World
from virtual_sim.nav_core import (
    build_clearance, choose_approach, in_bounds, lookahead_target,
    plan_path, world_to_cell, wrap_angle)
from virtual_sim.qr_asset import QR_ASSETS

RES = 0.1
SIZE = 60  # 6m x 6m


def _map(occupied):
    occupied = np.asarray(occupied, dtype=bool)
    return OccupancyMap(
        occupied=occupied, unknown=np.zeros_like(occupied), resolution=RES,
        origin=(0.0, 0.0), width_m=SIZE * RES, height_m=SIZE * RES)


def _wall_map():
    """竖墙在 col=30、row 0..39；row 40..59 留门洞（世界 y 较低的 2m）。"""
    occupied = np.zeros((SIZE, SIZE), dtype=bool)
    occupied[0:40, 30] = True
    return _map(occupied)


def _path_min_clearance(occupancy, clearance, points, step_ratio=0.2):
    worst = 1e9
    for a, b in zip(points[:-1], points[1:]):
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(1, int(dist / (RES * step_ratio)))
        for i in range(steps + 1):
            t = i / float(steps)
            x = a[0] + (b[0] - a[0]) * t
            y = a[1] + (b[1] - a[1]) * t
            row, col = world_to_cell(occupancy, x, y)
            if not in_bounds(clearance.shape, row, col):
                return -1.0
            worst = min(worst, float(clearance[row, col]))
    return worst


def test_clearance_zero_on_wall_and_grows():
    occupancy = _wall_map()
    clearance = build_clearance(occupancy.occupied, occupancy.resolution)
    assert clearance.shape == occupancy.occupied.shape
    assert clearance[~occupancy.occupied].max() > 0.5
    assert clearance[0:40, 30].max() == 0.0
    # 墙边第 1 格（0.1m）近似 0.1m，chamfer 误差允许 20%
    assert 0.08 <= clearance[10, 29] <= 0.12
    assert 0.08 <= clearance[10, 31] <= 0.12


def test_plan_path_goes_through_the_door():
    occupancy = _wall_map()
    clearance = build_clearance(occupancy.occupied, occupancy.resolution)
    start = (1.5, 4.5)
    goal = (4.5, 1.5)
    path = plan_path(occupancy, start, goal, 0.2, clearance=clearance)
    assert path is not None
    assert path[0] == start and path[-1] == goal
    # 只能从门洞（row>=40，世界 y<1.95）穿过去：沿路径密集采样，
    # 验穿墙线 x≈3.0 处的所有点都在门洞高度以下
    crossed = []
    for a, b in zip(path[:-1], path[1:]):
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = max(1, int(dist / (RES * 0.2)))
        for i in range(steps + 1):
            t = i / float(steps)
            x = a[0] + (b[0] - a[0]) * t
            y = a[1] + (b[1] - a[1]) * t
            if abs(x - 3.0) < 0.05:
                crossed.append(y)
    assert crossed
    assert max(crossed) < 1.98
    # 平滑后仍要留够离墙余量（车身半径 0.11，阈值 0.2）
    assert _path_min_clearance(
        occupancy, clearance, path) >= 0.2 * 0.95


def test_plan_path_returns_none_when_sealed():
    occupied = np.zeros((SIZE, SIZE), dtype=bool)
    occupied[:, 30] = True  # 整面墙封死
    occupancy = _map(occupied)
    clearance = build_clearance(occupancy.occupied, occupancy.resolution)
    assert plan_path(occupancy, (1.0, 3.0), (5.0, 3.0), 0.2,
                     clearance=clearance) is None


def test_choose_approach_backs_off_from_dock():
    occupied = np.zeros((SIZE, SIZE), dtype=bool)
    occupied[:, 44] = True  # 舱位前方 0.4m 的墙
    occupancy = _map(occupied)
    clearance = build_clearance(occupancy.occupied, occupancy.resolution)
    dock = (4.0, 3.0, 0.0)
    ax, ay = choose_approach(occupancy, clearance, dock, back=0.9,
                             min_clearance=0.16)
    assert abs(ay - 3.0) < 0.06
    dist = math.hypot(ax - dock[0], ay - dock[1])
    assert 0.7 <= dist <= 0.95
    assert ax < dock[0]


def test_lookahead_uses_projection_not_nearest_vertex():
    """回归：平滑长段上按最近顶点取点会让车绕着预瞄点打转。"""
    path = [(0.0, 0.0), (2.0, 0.0)]
    # 车在路径 0.5m 处、横向偏 0.1m：预瞄点应是 (1.5, 0)
    assert lookahead_target(path, 0.5, 0.1, 1.0) == (1.5, 0.0)
    # 超过终点就取终点
    assert lookahead_target(path, 1.0, 0.0, 1.0) == (2.0, 0.0)
    assert lookahead_target([(0.0, 0.0), (0.2, 0.0)], 0.0, 0.0, 1.0) == (
        0.2, 0.0)
    assert lookahead_target([], 0.0, 0.0, 0.5) is None


def test_wrap_angle():
    assert abs(wrap_angle(math.pi + 0.1) + math.pi - 0.1) < 1e-9
    assert abs(wrap_angle(-math.pi - 0.1) - (math.pi - 0.1)) < 1e-9
    assert abs(wrap_angle(0.3) - 0.3) < 1e-12


def test_world_map_markers_are_drawn():
    package_dir = os.path.dirname(
        os.path.dirname(os.path.abspath(__import__('virtual_sim').__file__)))
    map_yaml = os.path.join(package_dir, 'maps', 'WHEELTEC.yaml')
    if not os.path.exists(map_yaml):
        return
    world = World(
        map_yaml=map_yaml, map_ppm=40, camera_w=64, camera_h=48,
        map_qr=(0.0, 0.0), map_qr_size=0.6,
        map_markers=[(1.0, 1.0, 0.6, QR_ASSETS['park'], 'PARK')])
    assert len(world.markers) == 2
    assert world.markers[0][4] == 'DOCK'
    assert world.markers[1][4] == 'PARK'
    assert world.image.size[0] > 0
