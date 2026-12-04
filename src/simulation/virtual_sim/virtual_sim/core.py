"""二维虚拟仿真核心（不依赖 ROS）。

World         生成俯视世界图、合成相机画面、深度图与激光雷达扫描。
SimCar        差速底盘运动积分与简单碰撞检测。

设计目标：
    - 不需要 Gazebo，一条命令就能在车上/电脑上跑通巡线、避障、二维码、泊车；
    - 相机画面是“俯视前向裁剪”，与真实相机视角不同，但巡线/二维码算法通用；
    - 画面非镜像：图像右侧 = 车右侧，与真实相机一致，转向符号不用改；
    - 雷达与深度图由同一世界模型生成，避障逻辑与实车一致。
"""

import math
import os
from dataclasses import dataclass

import numpy as np
from PIL import Image, ImageDraw

from virtual_sim.qr_asset import QR_MATRIX


@dataclass
class Pose2D:
    x: float
    y: float
    theta: float


@dataclass(frozen=True)
class OccupancyMap:
    """nav2 栅格地图（像素行 0 = 地图上边界 / 世界 y 最大处）。"""
    occupied: np.ndarray
    unknown: np.ndarray
    resolution: float
    origin: tuple
    width_m: float
    height_m: float


def load_occupancy_map(yaml_path):
    """读取 map_server 的 YAML + 图像，返回 OccupancyMap。

    三值语义与 ROS 一致：occupancy = (255 - 灰度)/255（negate=0），
    > occupied_thresh 为占用，< free_thresh 为可通行，其余为未知。
    """
    try:
        import yaml
    except ImportError as exc:  # pragma: no cover - 车上/电脑都装了
        raise RuntimeError('需要 PyYAML 才能读取地图 YAML') from exc

    with open(yaml_path, 'r', encoding='utf-8') as handle:
        meta = yaml.safe_load(handle) or {}
    image_path = meta.get('image')
    if not image_path:
        raise ValueError('地图 YAML 缺少 image 字段: %s' % yaml_path)
    if not os.path.isabs(image_path):
        image_path = os.path.join(
            os.path.dirname(os.path.abspath(yaml_path)), image_path)
    with Image.open(image_path) as img:
        pixels = np.asarray(img.convert('L'), dtype=np.uint8)

    resolution = float(meta.get('resolution', 0.05))
    origin = list(meta.get('origin') or [0.0, 0.0, 0.0])[:2]
    negate = bool(int(meta.get('negate', 0)))
    occupied_thresh = float(meta.get('occupied_thresh', 0.65))
    free_thresh = float(meta.get('free_thresh', 0.196))

    if negate:
        occupancy = pixels.astype(np.float32) / 255.0
    else:
        occupancy = (255.0 - pixels.astype(np.float32)) / 255.0
    occupied = occupancy > occupied_thresh
    free = occupancy < free_thresh
    return OccupancyMap(
        occupied=occupied,
        unknown=~(occupied | free),
        resolution=resolution,
        origin=(float(origin[0]), float(origin[1])),
        width_m=float(pixels.shape[1] * resolution),
        height_m=float(pixels.shape[0] * resolution))


class World:
    def __init__(self, size_m=6.0, ppm=300, near=0.25, far=2.25,
                 lateral_span=1.6, camera_w=640, camera_h=480,
                 qr_matrix=None, map_yaml=None, map_ppm=160,
                 map_start=None, map_qr=None, map_qr_size=0.60,
                 map_markers=None):
        # 二维码板内容：默认旧 JSON 码；sim_node 可按 qr_asset 参数
        # 换成 URL 码（QR_ASSETS 里的任一矩阵）
        self.qr_matrix = list(qr_matrix) if qr_matrix else list(QR_MATRIX)
        self.near = float(near)
        self.far = float(far)
        self.lateral_span = float(lateral_span)
        self.camera_w = int(camera_w)
        self.camera_h = int(camera_h)

        # map_yaml 非空时，用真实栅格地图当场地（WHEELTEC.pgm 等）；
        # 否则用下面的合成 6m 小世界（保持默认行为不变）。
        self.map = load_occupancy_map(map_yaml) if map_yaml else None
        self.map_mode = self.map is not None
        if self.map_mode:
            self.ppm = int(map_ppm)
            self.size_m = max(self.map.width_m, self.map.height_m)
            self.width_m = self.map.width_m
            self.height_m = self.map.height_m
            self.origin = self.map.origin
            self.wall = 0.0
            self.obstacles = []
            self.path = []
            self.qr_center = (tuple(map_qr) if map_qr else
                              (self.width_m * 0.5, self.height_m * 0.5))
            self.qr_size = float(map_qr_size)
            # 地图上可画多块码板：1 号点是下单码，2/3/4 号车间各一块
            # 泊车对标码。元素 (x, y, size, matrix[, label])，全部只画
            # 在俯视图上，不改变栅格占用（深度/碰撞仍以地图为准）。
            self.markers = []
            if map_qr is not None:
                self.markers.append((
                    float(map_qr[0]), float(map_qr[1]),
                    float(map_qr_size), list(self.qr_matrix), 'DOCK'))
            for marker in (map_markers or []):
                try:
                    mx, my, size, matrix = marker[:4]
                except (TypeError, ValueError):
                    continue
                label = str(marker[4]) if len(marker) > 4 else 'PARK'
                self.markers.append((float(mx), float(my), float(size),
                                     list(matrix), label))
            self.start = (map_start if map_start is not None else
                          Pose2D(self.qr_center[0] - 1.5,
                                 self.qr_center[1], 0.0))
            # 全景取景框：只看“建过的图”（占用+空闲），四周留 0.6 m。
            # WHEELTEC.pgm 画布 19.2m，但实际场地只占中间几米，
            # 不裁的话全景里车小得看不清。
            self.view_roi = self._known_roi(margin=0.6)
            self.image = self._build_map_image()
        else:
            self.size_m = float(size_m)
            self.ppm = int(ppm)
            self.width_m = self.height_m = self.size_m
            self.origin = (0.0, 0.0)
            self.wall = 0.12
            # 障碍物放在赛道外侧，保证巡线路线本身畅通；
            # 想演示避障，把半径改大或手动把车开向它们即可。
            self.obstacles = [
                (1.35, 3.70, 0.18),
                (4.75, 1.20, 0.16),
            ]
            # 赛道终点 (4.6, 4.4) 朝 45°，二维码板正好在正前方 1.2m，
            # 这样相机在巡线末端就能完整看到码，泊车可以直接接管。
            self.path = [
                (0.70, 1.00), (1.60, 1.00), (2.20, 1.30), (2.80, 2.20),
                (3.40, 3.20), (4.20, 4.00), (4.60, 4.40),
            ]
            self.qr_center = (5.45, 5.25)
            self.qr_size = 0.70
            self.start = Pose2D(0.90, 1.00, 0.0)
            self.view_roi = (0.0, 0.0, self.size_m, self.size_m)
            self.image = self._build_image()

        self._depth_column = self._build_depth_column()
        self._overview_cache = {}

    # ------------------------------------------------------------------
    def _m(self, value):
        return value * self.ppm

    def _build_image(self):
        size = int(round(self.size_m * self.ppm))
        image = Image.new('RGB', (size, size), (236, 236, 236))
        draw = ImageDraw.Draw(image)

        # 1 米网格，方便肉眼判断位置
        grid = max(1, int(self.ppm))
        for tick in range(1, int(round(self.size_m))):
            xy = tick * grid
            draw.line([(xy, 0), (xy, size)], fill=(222, 222, 222), width=1)
            draw.line([(0, xy), (size, xy)], fill=(222, 222, 222), width=1)

        # 边界墙
        wall = int(self.wall * self.ppm)
        draw.rectangle([0, 0, size - 1, size - 1], outline=(55, 55, 60),
                       width=wall)

        # 巡线路径
        points = [(self._m(x), self._m(y)) for x, y in self.path]
        draw.line(points, fill=(25, 25, 25),
                  width=max(4, int(0.045 * self.ppm)), joint='curve')

        # 障碍物
        for x, y, radius in self.obstacles:
            cx, cy = self._m(x), self._m(y)
            r = max(6, int(radius * self.ppm))
            draw.ellipse([cx - r, cy - r, cx + r, cy + r],
                         fill=(210, 70, 60), outline=(120, 20, 20), width=3)

        # 二维码地标
        qx, qy = self._m(self.qr_center[0]), self._m(self.qr_center[1])
        half = int(self.qr_size * self.ppm / 2)
        draw.rectangle([qx - half, qy - half, qx + half, qy + half],
                       fill=(255, 255, 255), outline=(20, 20, 20), width=2)
        qr_img = self._qr_image(self.qr_matrix)
        qr_px = int(self.qr_size * 0.82 * self.ppm)
        qr_img = qr_img.resize((qr_px, qr_px), Image.NEAREST)
        image.paste(qr_img, (int(qx - qr_px / 2), int(qy - qr_px / 2)))

        draw.text((int(self._m(self.qr_center[0])) - 24,
                   int(self._m(self.qr_center[1])) + half + 8),
                  'DOCK', fill=(20, 20, 20))
        draw.text((int(self._m(self.start.x)) - 22,
                   int(self._m(self.start.y)) - 22),
                  'START', fill=(20, 20, 20))
        return image

    def _to_px(self, x, y, image):
        """世界坐标 → 显示图像像素（图像 y 轴向下）。"""
        sx = image.width / self.width_m
        sy = image.height / self.height_m
        return ((x - self.origin[0]) * sx,
                image.height - (y - self.origin[1]) * sy)

    def _known_roi(self, margin=0.6):
        """已建图区域（占用+空闲）的世界坐标包围盒，四周留 margin 米。"""
        known = self.map.occupied | ~self.map.unknown
        if not known.any():
            return (self.origin[0], self.origin[1],
                    self.origin[0] + self.width_m,
                    self.origin[1] + self.height_m)
        rows, cols = np.nonzero(known)
        res = self.map.resolution
        npix_h = known.shape[0]
        x0 = self.origin[0] + float(cols.min()) * res - margin
        x1 = self.origin[0] + (float(cols.max()) + 1.0) * res + margin
        y0 = self.origin[1] + (npix_h - 1 - float(rows.max())) * res - margin
        y1 = self.origin[1] + (npix_h - float(rows.min())) * res + margin
        return (max(x0, self.origin[0]), max(y0, self.origin[1]),
                min(x1, self.origin[0] + self.width_m),
                min(y1, self.origin[1] + self.height_m))

    def _build_map_image(self):
        """把栅格地图放大成仿真俯视图，并画上网格、起点和二维码板。"""
        occupied = self.map.occupied
        unknown = self.map.unknown
        rgb = np.empty(occupied.shape + (3,), dtype=np.uint8)
        rgb[...] = (190, 190, 196)                    # 未知区域浅灰
        rgb[~(occupied | unknown)] = (236, 236, 236)  # 可通行
        rgb[occupied] = (55, 55, 60)                  # 墙/障碍

        width_px = int(round(self.width_m * self.ppm))
        height_px = int(round(self.height_m * self.ppm))
        image = Image.fromarray(rgb, 'RGB').resize(
            (width_px, height_px), Image.NEAREST)
        draw = ImageDraw.Draw(image)

        # 1 米网格，方便肉眼对照真实世界坐标
        for tick in range(math.ceil(self.origin[0]),
                          math.floor(self.origin[0] + self.width_m) + 1):
            x = (tick - self.origin[0]) * width_px / self.width_m
            draw.line([(x, 0), (x, height_px)], fill=(222, 222, 222), width=1)
        for tick in range(math.ceil(self.origin[1]),
                          math.floor(self.origin[1] + self.height_m) + 1):
            y = height_px - (tick - self.origin[1]) * height_px / self.height_m
            draw.line([(0, y), (width_px, y)], fill=(222, 222, 222), width=1)

        # 二维码地标（画在地图上，不改变栅格占用）
        for mx, my, size, matrix, label in self.markers:
            qx, qy = self._to_px(mx, my, image)
            half = size * image.width / self.width_m / 2.0
            draw.rectangle([qx - half, qy - half, qx + half, qy + half],
                           fill=(255, 255, 255), outline=(20, 20, 20),
                           width=2)
            qr_img = self._qr_image(matrix)
            qr_px = max(1, int(size * 0.82 * image.width / self.width_m))
            qr_img = qr_img.resize((qr_px, qr_px), Image.NEAREST)
            image.paste(qr_img, (int(qx - qr_px / 2), int(qy - qr_px / 2)))
            draw.text((qx + half + 6, qy - 6), label, fill=(20, 20, 20))

        sx, sy = self._to_px(self.start.x, self.start.y, image)
        draw.text((sx - 20, sy - 20), 'START', fill=(20, 20, 20))
        return image

    @staticmethod
    def _qr_image(matrix):
        n = len(matrix)
        img = Image.new('RGB', (n, n), (255, 255, 255))
        pixels = img.load()
        for row, line in enumerate(matrix):
            for col, value in enumerate(line):
                if value == '1':
                    pixels[col, row] = (0, 0, 0)
        return img

    def _build_depth_column(self):
        """每一行像素对应的前向地面距离（米），上远下近。"""
        span = self.far - self.near
        depth = np.empty(self.camera_h, dtype=np.float32)
        for v in range(self.camera_h):
            depth[v] = self.near + span * (1.0 - v / max(1, self.camera_h - 1))
        return depth

    # ------------------------------------------------------------------
    def render_camera(self, pose):
        """返回 (H, W, 3) uint8 RGB 前向俯视图。

        非镜像约定：图像右侧对应车体右侧（ROS 中 -y），
        这样巡线的左右符号与真实相机完全一致。
        PIL 的 AFFINE 是“输出 → 输入”的逆映射。
        """
        width, height = self.camera_w, self.camera_h
        ppm = self.ppm
        ls = self.lateral_span / max(1, width - 1)
        k = (self.far - self.near) / max(1, height - 1)
        cx = (width - 1) / 2.0
        cos_t = math.cos(pose.theta)
        sin_t = math.sin(pose.theta)

        if self.map_mode:
            # 地图图像 y 轴向下且带 origin 偏移，系数与合成世界不同
            sx = self.image.width / self.width_m
            sy = self.image.height / self.height_m
            ox, oy = self.origin
            a = sx * ls * sin_t
            b = -sx * k * cos_t
            c = sx * (pose.x + self.far * cos_t - cx * ls * sin_t - ox)
            d = sy * ls * cos_t
            e = sy * k * sin_t
            f = (self.image.height -
                 sy * (pose.y + self.far * sin_t + cx * ls * cos_t - oy))
        else:
            a = ppm * ls * sin_t
            b = -ppm * k * cos_t
            c = ppm * (pose.x + self.far * cos_t - cx * ls * sin_t)
            d = -ppm * ls * cos_t
            e = -ppm * k * sin_t
            f = ppm * (pose.y + self.far * sin_t + cx * ls * cos_t)

        view = self.image.transform(
            (width, height), Image.AFFINE, (a, b, c, d, e, f),
            resample=Image.BILINEAR, fillcolor=(0, 0, 0))
        return np.asarray(view, dtype=np.uint8)

    def render_overview(self, pose, size=640):
        """返回“上帝视角”全景图：整张场地 + 车位置/朝向 + 相机视野。

        与 render_camera 的前向裁剪不同，这里不做透视，而是把
        view_roi（地图模式=已建图区域，合成世界=整张场地）缩到 size 宽，
        再叠上：
          - 橙色三角 = 车（尖端朝 yaw）；
          - 蓝色矩形 = 相机能看到的范围（near~far，±lateral_span/2）。
        地图模式和合成世界通用，供网页端看全局。
        """
        width = int(max(120, size))
        if width not in self._overview_cache:
            vx0, vy0, vx1, vy1 = self.view_roi
            vw = max(vx1 - vx0, 1e-3)
            vh = max(vy1 - vy0, 1e-3)
            height = max(60, int(round(width * vh / vw)))
            # 先按世界坐标裁出取景框，再缩放到目标宽度
            ix = self.image.width / self.width_m
            iy = self.image.height / self.height_m
            ox, oy = self.origin
            box = (int(round((vx0 - ox) * ix)),
                   int(round(self.image.height - (vy1 - oy) * iy)),
                   int(round((vx1 - ox) * ix)),
                   int(round(self.image.height - (vy0 - oy) * iy)))
            self._overview_cache[width] = (
                self.image.crop(box).resize((width, height), Image.BILINEAR),
                (vx0, vy0, vw, vh))
        base, view = self._overview_cache[width]
        image = base.copy()
        draw = ImageDraw.Draw(image, 'RGBA')

        vx0, vy0, vw, vh = view
        sx = image.width / vw
        sy = image.height / vh

        def to_px(x, y):
            return ((x - vx0) * sx, image.height - (y - vy0) * sy)

        cos_t, sin_t = math.cos(pose.theta), math.sin(pose.theta)

        # 相机视野矩形：近边/远边 × 左右半宽
        half = self.lateral_span / 2.0
        corners = []
        for dist, lat in ((self.near, half), (self.near, -half),
                          (self.far, -half), (self.far, half)):
            corners.append(to_px(pose.x + dist * cos_t - lat * sin_t,
                                 pose.y + dist * sin_t + lat * cos_t))
        draw.polygon(corners, fill=(30, 144, 255, 55),
                     outline=(30, 144, 255, 220))

        # 车体三角：米制尺寸与 SimCar 相近，尖端朝车头
        nose, tail, half_w = 0.30, 0.20, 0.17
        triangle = [
            to_px(pose.x + nose * cos_t, pose.y + nose * sin_t),
            to_px(pose.x - tail * cos_t - half_w * sin_t,
                  pose.y - tail * sin_t + half_w * cos_t),
            to_px(pose.x - tail * cos_t + half_w * sin_t,
                  pose.y - tail * sin_t - half_w * cos_t),
        ]
        draw.polygon(triangle, fill=(255, 140, 0, 255),
                     outline=(110, 55, 0, 255))
        return np.asarray(image.convert('RGB'), dtype=np.uint8)

    def render_depth(self, pose):
        """返回 (H, W) float32，单位米。

        每列是一条与车头同向的平行射线：先求该列到墙/障碍的距离，
        像素深度取“地面距离”和“遮挡距离”的较小值，
        因此障碍物会在深度图上形成一段近值，与真实深度相机一致。
        """
        width, height = self.camera_w, self.camera_h
        ls = self.lateral_span / max(1, width - 1)
        cx = (width - 1) / 2.0
        max_range = self.far

        u = np.arange(width, dtype=np.float64)
        lateral = -(u - cx) * ls      # 车体系 y（左正右负）
        cos_t = math.cos(pose.theta)
        sin_t = math.sin(pose.theta)

        ox = pose.x - lateral * sin_t
        oy = pose.y + lateral * cos_t

        if self.map_mode:
            hit = self._map_ray_distance(ox, oy, cos_t, sin_t, max_range)
        else:
            hit = np.full(width, max_range, dtype=np.float64)

            if abs(cos_t) > 1e-9:
                target = (self.size_m - self.wall if cos_t > 0.0
                          else self.wall)
                t = (target - ox) / cos_t
                hit = np.minimum(hit, np.where(t > 0.02, t, max_range))
            if abs(sin_t) > 1e-9:
                target = (self.size_m - self.wall if sin_t > 0.0
                          else self.wall)
                t = (target - oy) / sin_t
                hit = np.minimum(hit, np.where(t > 0.02, t, max_range))

            for obs_x, obs_y, radius in self.obstacles:
                fx = ox - obs_x
                fy = oy - obs_y
                b = 2.0 * (fx * cos_t + fy * sin_t)
                c = fx * fx + fy * fy - radius * radius
                disc = b * b - 4.0 * c
                valid = disc >= 0.0
                if not bool(valid.any()):
                    continue
                root = np.sqrt(np.maximum(disc, 0.0))
                t = (-b - root) / 2.0
                t = np.where(valid & (t > 0.02), t, max_range)
                hit = np.minimum(hit, t)

        depth = np.minimum(self._depth_column[:, None].astype(np.float64),
                           hit[None, :])
        return depth.astype(np.float32)

    # ------------------------------------------------------------------
    def scan(self, pose, rays=360, max_range=8.0):
        """返回 (ranges list, angle_min, angle_increment)。"""
        ang_min = -math.pi
        increment = 2.0 * math.pi / rays
        if self.map_mode:
            angles = ang_min + increment * np.arange(rays, dtype=np.float64)
            distances = self._map_ray_distance(
                pose.x, pose.y, np.cos(angles), np.sin(angles), max_range)
            return [float(v) for v in distances], ang_min, increment

        ranges = []
        angle_min = ang_min
        xmin, xmax = self.wall, self.size_m - self.wall
        ymin, ymax = self.wall, self.size_m - self.wall

        for i in range(rays):
            angle = angle_min + i * increment
            dx = math.cos(angle)
            dy = math.sin(angle)
            distance = max_range

            # 到四面墙
            if dx > 1e-9:
                candidate = (xmax - pose.x) / dx
                if candidate >= 0:
                    distance = min(distance, candidate)
            elif dx < -1e-9:
                candidate = (xmin - pose.x) / dx
                if candidate >= 0:
                    distance = min(distance, candidate)
            if dy > 1e-9:
                candidate = (ymax - pose.y) / dy
                if candidate >= 0:
                    distance = min(distance, candidate)
            elif dy < -1e-9:
                candidate = (ymin - pose.y) / dy
                if candidate >= 0:
                    distance = min(distance, candidate)

            # 到圆形障碍
            for ox, oy, radius in self.obstacles:
                fx, fy = pose.x - ox, pose.y - oy
                b = 2.0 * (fx * dx + fy * dy)
                c = fx * fx + fy * fy - radius * radius
                disc = b * b - 4.0 * c
                if disc < 0.0:
                    continue
                root = math.sqrt(disc)
                t1 = (-b - root) / 2.0
                t2 = (-b + root) / 2.0
                for t in (t1, t2):
                    if t > 0.02:
                        distance = min(distance, t)
                        break

            ranges.append(float(min(max_range, distance)))
        return ranges, angle_min, increment

    # ------------------------------------------------------------------
    def _map_ray_distance(self, ox, oy, dx, dy, max_range, step=0.02):
        """在栅格地图上做射线步进，返回各射线到占用格的最近距离。

        参数支持 numpy 广播：深度图传 (W,) 起点 + 标量方向，
        雷达传标量起点 + (R,) 方向；返回形状与广播后的起点/方向一致。
        """
        steps = np.arange(step, max_range + 1e-9, step, dtype=np.float64)
        xs = (np.expand_dims(np.asarray(ox, dtype=np.float64), -1) +
              np.expand_dims(np.asarray(dx, dtype=np.float64), -1) * steps)
        ys = (np.expand_dims(np.asarray(oy, dtype=np.float64), -1) +
              np.expand_dims(np.asarray(dy, dtype=np.float64), -1) * steps)

        occupied = self.map.occupied
        height, width = occupied.shape
        resolution = self.map.resolution
        ix = np.floor((xs - self.origin[0]) / resolution).astype(np.int64)
        iy = np.floor((ys - self.origin[1]) / resolution).astype(np.int64)
        row = height - 1 - iy
        inside = (ix >= 0) & (ix < width) & (row >= 0) & (row < height)

        blocked = np.zeros(xs.shape, dtype=bool)
        blocked[inside] = occupied[row[inside], ix[inside]]
        first = blocked.argmax(axis=-1)
        hit = blocked.any(axis=-1)
        return np.where(hit, steps[first], max_range)

    def map_collides(self, x, y, body_radius):
        """地图模式下按车身半径采样占用格（出界也算碰撞）。"""
        occupied = self.map.occupied
        height, width = occupied.shape
        resolution = self.map.resolution
        points = [(x, y)]
        for index in range(12):
            angle = 2.0 * math.pi * index / 12.0
            for scale in (0.6, 1.0):
                points.append((x + body_radius * scale * math.cos(angle),
                               y + body_radius * scale * math.sin(angle)))
        for px, py in points:
            ix = int(math.floor((px - self.origin[0]) / resolution))
            iy = int(math.floor((py - self.origin[1]) / resolution))
            row = height - 1 - iy
            if not (0 <= ix < width and 0 <= row < height):
                return True
            if occupied[row, ix]:
                return True
        return False


class SimCar:
    def __init__(self, pose, max_linear=0.5, max_angular=1.5,
                 body_radius=0.11):
        self.pose = Pose2D(pose.x, pose.y, pose.theta)
        self.start = Pose2D(pose.x, pose.y, pose.theta)
        self.max_linear = abs(float(max_linear))
        self.max_angular = abs(float(max_angular))
        self.body_radius = float(body_radius)

    def reset(self):
        self.pose = Pose2D(self.start.x, self.start.y, self.start.theta)

    def step(self, linear, angular, dt):
        v = max(-self.max_linear, min(self.max_linear, float(linear)))
        w = max(-self.max_angular, min(self.max_angular, float(angular)))
        half = 0.5 * w * dt
        self.pose.x += v * math.cos(self.pose.theta + half) * dt
        self.pose.y += v * math.sin(self.pose.theta + half) * dt
        self.pose.theta = math.atan2(
            math.sin(self.pose.theta + half * 2.0),
            math.cos(self.pose.theta + half * 2.0))
        return v, w

    def clamp_to_world(self, world):
        if world.map_mode:
            ox, oy = world.origin
            margin = self.body_radius
            self.pose.x = max(ox + margin,
                              min(ox + world.width_m - margin, self.pose.x))
            self.pose.y = max(oy + margin,
                              min(oy + world.height_m - margin, self.pose.y))
            return
        margin = world.wall + self.body_radius
        self.pose.x = max(margin, min(world.size_m - margin, self.pose.x))
        self.pose.y = max(margin, min(world.size_m - margin, self.pose.y))

    def collides(self, world):
        if world.map_mode:
            return world.map_collides(self.pose.x, self.pose.y,
                                      self.body_radius)
        for ox, oy, radius in world.obstacles:
            if math.hypot(self.pose.x - ox,
                          self.pose.y - oy) < radius + self.body_radius:
                return True
        return False
