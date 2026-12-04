"""虚拟仿真核心的测试：几何、渲染方向、深度与雷达。"""

import math

import numpy as np
import pytest

from virtual_sim.core import (Pose2D, SimCar, World, load_occupancy_map)
from virtual_sim.qr_asset import QR_ASSETS, QR_MATRIX, QR_PAYLOADS, QR_PAYLOAD


@pytest.fixture(scope='module')
def world():
    return World(ppm=150, camera_w=320, camera_h=240, size_m=6.0)


def test_qr_asset_is_square_and_decodable_size():
    assert len(QR_MATRIX) == 37
    assert all(len(row) == 37 for row in QR_MATRIX)
    assert all(set(row) <= {'0', '1'} for row in QR_MATRIX)
    assert 'door_3' in QR_PAYLOAD


def test_qr_assets_contains_url_variants():
    assert set(QR_ASSETS) == {'legacy', 'url_food', 'url_daily',
                              'url_electronics', 'park'}
    assert QR_ASSETS['legacy'] == QR_MATRIX
    for name, matrix in QR_ASSETS.items():
        n = len(matrix)
        assert n > 0 and all(len(row) == n for row in matrix), name
        assert all(set(row) <= {'0', '1'} for row in matrix), name
    for key in ('food', 'daily', 'electronics'):
        assert QR_PAYLOADS['url_' + key] == (
            'http://192.168.0.100:3000/api/' + key)
    # 泊车码不带 destination，mission_manager/qr_order_resolver 都会忽略
    assert QR_PAYLOADS['park'] == '{"park":true}'
    assert 'destination' not in QR_PAYLOADS['park']


def test_world_accepts_custom_qr_matrix():
    matrix = QR_ASSETS['url_food']
    world = World(ppm=50, camera_w=64, camera_h=48, size_m=6.0,
                  qr_matrix=matrix)
    assert world.qr_matrix == matrix
    assert world._qr_image(world.qr_matrix).size == (25, 25)

    default = World(ppm=50, camera_w=64, camera_h=48, size_m=6.0)
    assert default.qr_matrix == QR_MATRIX


def test_start_is_inside_world(world):
    assert 0 < world.start.x < world.size_m
    assert 0 < world.start.y < world.size_m


def test_camera_shape_and_dtype(world):
    frame = world.render_camera(world.start)
    assert frame.shape == (240, 320, 3)
    assert frame.dtype == np.uint8


def test_camera_is_not_mirrored(world):
    """车头朝 +x 时，世界 -y 在图像右侧——与真实相机一致。"""
    world.image.putpixel((int(1.9 * world.ppm), int(0.6 * world.ppm)),
                         (0, 0, 255))
    for dx in range(3):
        for dy in range(3):
            world.image.putpixel(
                (int(1.9 * world.ppm) + dx, int(0.6 * world.ppm) + dy),
                (0, 0, 255))
            world.image.putpixel(
                (int(1.9 * world.ppm) + dx, int(1.4 * world.ppm) + dy),
                (0, 255, 0))

    frame = world.render_camera(world.start).astype(int)
    blue = (frame[:, :, 2] > 180) & (frame[:, :, 0] < 80)
    green = (frame[:, :, 1] > 180) & (frame[:, :, 0] < 80)
    assert blue.any() and green.any()

    blue_x = np.argwhere(blue)[:, 1].mean()
    green_x = np.argwhere(green)[:, 1].mean()
    assert blue_x > 160, '右侧物体应出现在图像右半边'
    assert green_x < 160, '左侧物体应出现在图像左半边'


def test_camera_looks_forward(world):
    """车正前方 1.5m 处的标记应出现在画面中。"""
    px = int((world.start.x + 1.5) * world.ppm)
    py = int(world.start.y * world.ppm)
    for dx in range(-3, 4):
        for dy in range(-3, 4):
            world.image.putpixel((px + dx, py + dy), (255, 0, 255))
    frame = world.render_camera(world.start).astype(int)
    magenta = ((frame[:, :, 0] > 180) & (frame[:, :, 2] > 180)
               & (frame[:, :, 1] < 90))
    assert magenta.any()
    rows = np.argwhere(magenta)[:, 0]
    assert rows.max() < 240


def test_depth_shape_and_range(world):
    depth = world.render_depth(world.start)
    assert depth.shape == (240, 320)
    assert depth.dtype == np.float32
    finite = depth[np.isfinite(depth)]
    assert finite.min() >= world.near - 1e-6
    assert finite.max() <= world.far + 1e-6


def test_depth_top_is_further_than_bottom(world):
    depth = world.render_depth(world.start)
    column = depth[:, 160]
    assert column[0] > column[-1]


def test_depth_obstacle_occludes(world):
    """障碍物正前方时，其后方的深度应被“拉近”。"""
    pose = Pose2D(1.0, 3.70, 0.0)      # 正对 (1.35, 3.70) 的障碍
    depth = world.render_depth(pose)
    center = depth[:, 160]
    # 障碍在正前方 0.35m，画面中心列不应出现 1.5m 以上的远距离
    assert np.nanmin(center) < 0.6


def test_scan_ranges(world):
    ranges, angle_min, increment = world.scan(world.start, rays=90,
                                              max_range=8.0)
    assert len(ranges) == 90
    assert angle_min == pytest.approx(-math.pi)
    assert increment == pytest.approx(2.0 * math.pi / 90)
    assert all(0.0 < value <= 8.0 for value in ranges)


def test_scan_detects_obstacle(world):
    pose = Pose2D(1.0, 3.70, 0.0)
    ranges, angle_min, increment = world.scan(pose, rays=360)
    # 正前方 0° 对应的索引
    index = int(round((0.0 - angle_min) / increment)) % 360
    assert ranges[index] < 0.5


def test_scan_wall_ahead(world):
    pose = Pose2D(5.0, 3.0, 0.0)
    ranges, angle_min, increment = world.scan(pose, rays=360)
    index = int(round((0.0 - angle_min) / increment)) % 360
    assert ranges[index] == pytest.approx(world.size_m - world.wall - 5.0,
                                          abs=0.05)


def test_simcar_straight_line():
    car = SimCar(Pose2D(1.0, 1.0, 0.0))
    car.step(0.5, 0.0, 1.0)
    assert car.pose.x == pytest.approx(1.5)
    assert car.pose.y == pytest.approx(1.0)
    assert car.pose.theta == pytest.approx(0.0)


def test_simcar_turn_left_increases_yaw():
    car = SimCar(Pose2D(1.0, 1.0, 0.0))
    car.step(0.0, 1.0, 0.5)
    assert car.pose.theta == pytest.approx(0.5, abs=1e-6)


def test_simcar_clamps_command():
    car = SimCar(Pose2D(1.0, 1.0, 0.0), max_linear=0.3, max_angular=0.5)
    v, w = car.step(5.0, 5.0, 0.1)
    assert v == pytest.approx(0.3)
    assert w == pytest.approx(0.5)


def test_simcar_reset_and_collision(world):
    car = SimCar(Pose2D(world.start.x, world.start.y, world.start.theta))
    car.step(0.2, 0.0, 0.5)
    car.reset()
    assert car.pose.x == pytest.approx(world.start.x)

    obstacle = world.obstacles[0]
    car.pose = Pose2D(obstacle[0], obstacle[1], 0.0)
    assert car.collides(world)

    car.pose = Pose2D(1.0, 1.0, 0.0)
    assert not car.collides(world)


def test_simcar_clamped_inside_walls(world):
    car = SimCar(Pose2D(0.0, 0.0, 0.0))
    car.clamp_to_world(world)
    assert car.pose.x >= world.wall
    assert car.pose.y >= world.wall


# ----------------------------------------------------------------------
# 真实栅格地图模式（map_yaml）
# ----------------------------------------------------------------------

def _write_map(tmp_path, occupied=(), unknown=(), width=60, height=60):
    """写一张 6m x 6m、origin=(-1,-1) 的测试地图，返回 YAML 路径。"""
    from PIL import Image
    pixels = np.full((height, width), 254, dtype=np.uint8)
    for x0, y0, x1, y1 in occupied:
        pixels[y0:y1, x0:x1] = 0
    for x0, y0, x1, y1 in unknown:
        pixels[y0:y1, x0:x1] = 205
    image_path = tmp_path / 'test_map.pgm'
    Image.fromarray(pixels).save(image_path)
    yaml_path = tmp_path / 'test_map.yaml'
    yaml_path.write_text(
        'image: %s\nmode: trinary\nresolution: 0.1\n'
        'origin: [-1.0, -1.0, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.196\n' % image_path.name,
        encoding='utf-8')
    return str(yaml_path)


def _map_world(tmp_path, **kwargs):
    yaml_path = _write_map(tmp_path, kwargs.pop('occupied', ()),
                           kwargs.pop('unknown', ()))
    options = dict(map_yaml=yaml_path, map_ppm=100, camera_w=320,
                   camera_h=240, map_start=Pose2D(0.0, 0.0, 0.0),
                   map_qr=(2.0, 0.0), map_qr_size=0.4)
    options.update(kwargs)
    return World(**options)


def test_load_occupancy_map_three_values(tmp_path):
    yaml_path = _write_map(tmp_path, occupied=[(10, 10, 20, 20)],
                           unknown=[(30, 30, 40, 40)])
    grid = load_occupancy_map(yaml_path)
    assert grid.width_m == pytest.approx(6.0)
    assert grid.height_m == pytest.approx(6.0)
    assert grid.occupied[10, 10]
    assert grid.unknown[30, 30]
    assert not grid.occupied[50, 50] and not grid.unknown[50, 50]
    assert grid.occupied.sum() == 100
    assert grid.unknown.sum() == 100


def test_map_world_uses_real_dimensions(tmp_path):
    world = _map_world(tmp_path)
    assert world.map_mode is True
    assert world.width_m == pytest.approx(6.0)
    assert world.height_m == pytest.approx(6.0)
    assert world.image.size == (600, 600)
    assert world.start.x == pytest.approx(0.0)


def test_map_camera_not_mirrored(tmp_path):
    world = _map_world(tmp_path)
    for (x, y), color in (((1.0, -0.6), (0, 0, 255)),
                          ((1.0, 0.6), (0, 255, 0))):
        px, py = world._to_px(x, y, world.image)
        for dx in range(-2, 3):
            for dy in range(-2, 3):
                world.image.putpixel((int(px) + dx, int(py) + dy), color)
    frame = world.render_camera(world.start).astype(int)
    blue = (frame[:, :, 2] > 180) & (frame[:, :, 0] < 80)
    green = (frame[:, :, 1] > 180) & (frame[:, :, 0] < 80)
    assert blue.any() and green.any()
    assert np.argwhere(blue)[:, 1].mean() > 160
    assert np.argwhere(green)[:, 1].mean() < 160


def test_map_depth_hits_wall(tmp_path):
    world = _map_world(tmp_path, occupied=[(25, 0, 30, 60)])
    depth = world.render_depth(world.start)
    # 最上一行地面距离 = far，遮挡距离 = 1.5m（x=1.5 处的墙）
    assert depth[0, 160] == pytest.approx(1.5, abs=0.08)
    assert depth.shape == (240, 320)


def test_map_scan_hits_wall(tmp_path):
    world = _map_world(tmp_path, occupied=[(25, 0, 30, 60)])
    ranges, angle_min, increment = world.scan(
        world.start, rays=360, max_range=8.0)
    index = int(round((0.0 - angle_min) / increment)) % 360
    assert ranges[index] == pytest.approx(1.5, abs=0.08)


def test_map_collision_and_clamp(tmp_path):
    world = _map_world(tmp_path, occupied=[(25, 0, 30, 60)])
    car = SimCar(Pose2D(0.0, 0.0, 0.0))
    assert not car.collides(world)
    assert not world.map_collides(0.0, 0.0, car.body_radius)
    car.pose = Pose2D(1.5, 0.0, 0.0)
    assert car.collides(world)

    car.pose = Pose2D(100.0, -100.0, 0.0)
    car.clamp_to_world(world)
    assert car.pose.x <= world.origin[0] + world.width_m
    assert car.pose.y >= world.origin[1]


def test_map_qr_board_drawn(tmp_path):
    world = _map_world(tmp_path)
    px, py = world._to_px(2.0, 0.0, world.image)
    pixel = world.image.getpixel((int(px), int(py)))
    # 板中心应落在二维码的黑白模块上，而不是地图背景灰色
    assert pixel in ((0, 0, 0), (255, 255, 255))


def test_map_overview_car_and_fov(tmp_path):
    world = _map_world(tmp_path)
    size = 240
    frame = world.render_overview(world.start, size=size)
    height = int(round(size * world.height_m / world.width_m))
    assert frame.shape == (height, size, 3)
    assert frame.dtype == np.uint8

    def px(x, y):
        return (int(round((x - world.origin[0]) * size / world.width_m)),
                int(round(height - (y - world.origin[1]) * height /
                          world.height_m)))

    cx, cy = px(0.0, 0.0)
    # 车体是橙色三角，车中心必被填充
    assert tuple(frame[cy, cx]) == (255, 140, 0)

    # 车正前方 1 m 在相机视野矩形内，叠了一层蓝色
    fx, fy = px(1.0, 0.0)
    r, g, b = (int(v) for v in frame[fy, fx])
    assert b > r + 20
