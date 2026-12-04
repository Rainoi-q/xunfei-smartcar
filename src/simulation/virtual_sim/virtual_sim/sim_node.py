"""二维虚拟仿真节点：不需要 Gazebo，直接产出相机/深度/雷达/里程计。

订阅：
    /cmd_vel     geometry_msgs/Twist   与实车同一接口
    /sim/reset   std_msgs/Bool         true 回到起点

发布：
    /camera/color/image_raw  sensor_msgs/Image (rgb8)
    /camera/depth/image_raw  sensor_msgs/Image (32FC1，米)
    /scan                    sensor_msgs/LaserScan
    /odom                    nav_msgs/Odometry
    /sim/pose                std_msgs/String (JSON)
    /sim/overview            sensor_msgs/Image (rgb8) 俯视全景+车位姿
    TF: map -> odom -> base_link

用途：
    - 对应功能⑭ 虚拟仿真交互；
    - 没有场地/没上电时，用同一套感知与控制节点跑通巡线、避障、二维码、泊车；
    - 演示视频可录制 /hud/image，画面上同时有真实算法输出与仿真场景。

用法见 smartcar_bringup/launch/sim.launch.py。
"""

import array
import json
import math
import os
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import TransformBroadcaster

from virtual_sim.core import Pose2D, SimCar, World
from virtual_sim.qr_asset import QR_ASSETS


class VirtualSim(Node):
    def __init__(self):
        super().__init__('virtual_sim')

        self.declare_parameter('camera_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_topic', '/cmd_vel')

        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.declare_parameter('near', 0.25)
        self.declare_parameter('far', 2.25)
        self.declare_parameter('lateral_span', 1.6)
        self.declare_parameter('size_m', 6.0)
        self.declare_parameter('ppm', 300)

        self.declare_parameter('start_x', 0.90)
        self.declare_parameter('start_y', 1.00)
        self.declare_parameter('start_yaw', 0.0)
        self.declare_parameter('max_linear', 0.5)
        self.declare_parameter('max_angular', 1.5)

        self.declare_parameter('camera_rate', 10.0)
        self.declare_parameter('scan_rate', 10.0)
        self.declare_parameter('physics_rate', 50.0)
        self.declare_parameter('odom_rate', 20.0)
        self.declare_parameter('rays', 360)
        self.declare_parameter('max_range', 8.0)
        self.declare_parameter('range_noise', 0.0)

        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('camera_frame', 'camera_link')
        # 排查用：每 5 秒打印各定时器实际回调次数和相机耗时
        self.declare_parameter('debug_stats', False)
        # 演示用：任务 DONE/FAILED 后自动复位，循环跑（网页上一直是活动的）
        self.declare_parameter('auto_loop', False)
        self.declare_parameter('loop_delay', 6.0)
        # 场景里的固定二维码板：legacy（旧 JSON 码）/
        # url_food / url_daily / url_electronics（URL 码）
        self.declare_parameter('qr_asset', 'legacy')
        # 车间泊车码：按航点名前缀在地图上再画几块 PARK 码板，
        # 位置 = 航点坐标 + 沿航点朝向偏移 park_marker_offset（米）。
        # 仿真「扫码 → 开去车间」时泊车节点就是靠这几块码找停车位。
        self.declare_parameter('park_markers', '')
        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('park_marker_asset', 'park')
        self.declare_parameter('park_marker_offset', 0.60)
        self.declare_parameter('park_marker_size', 0.60)

        # 真实栅格地图模式：map_yaml 指向 WHEELTEC.yaml 时，
        # 用小车自己的地图当仿真场地（为空=原来的合成 6m 世界）。
        # 这些参数不要写进 params.yaml/params_sim.yaml 的 virtual_sim
        # 具名段，否则 launch 通配 dict 覆盖不了。
        # 实车场景：二维码贴在 1 号点（dock_1）正东侧的墙上，
        # 车停在房间中线（y=dock_1 的 y）朝 +x 看板。
        # 这个房间只有约 1.25 m 宽；走中线时两侧扫描最小约 0.76 m、
        # 深度 ROI 最小约 0.95 m，都不会触发避障急停。
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('map_ppm', 160)
        self.declare_parameter('map_qr_x', 1.30)
        self.declare_parameter('map_qr_y', -1.685)
        self.declare_parameter('map_qr_size', 0.60)
        self.declare_parameter('map_start_x', 0.22)
        self.declare_parameter('map_start_y', -1.685)
        self.declare_parameter('map_start_yaw', 0.0)

        # 俯视全景（网页端看整张地图和小车位置），5 Hz 足够
        self.declare_parameter('overview_topic', '/sim/overview')
        self.declare_parameter('overview_rate', 5.0)
        self.declare_parameter('overview_size', 720)

        asset_name = str(self.get_parameter('qr_asset').value or 'legacy')
        qr_matrix = QR_ASSETS.get(asset_name)
        if qr_matrix is None:
            self.get_logger().warning(
                '未知 qr_asset=%r，回退 legacy（可选: %s）' % (
                    asset_name, ', '.join(sorted(QR_ASSETS))))
            asset_name = 'legacy'
            qr_matrix = QR_ASSETS['legacy']
        self.qr_asset_name = asset_name

        map_yaml = str(self.get_parameter('map_yaml').value or '')
        if map_yaml:
            map_start = Pose2D(
                float(self.get_parameter('map_start_x').value),
                float(self.get_parameter('map_start_y').value),
                float(self.get_parameter('map_start_yaw').value))
            map_qr = (float(self.get_parameter('map_qr_x').value),
                      float(self.get_parameter('map_qr_y').value))
            park_markers = self._build_park_markers()
            self.world = World(
                near=float(self.get_parameter('near').value),
                far=float(self.get_parameter('far').value),
                lateral_span=float(self.get_parameter('lateral_span').value),
                camera_w=int(self.get_parameter('width').value),
                camera_h=int(self.get_parameter('height').value),
                qr_matrix=qr_matrix,
                map_yaml=map_yaml,
                map_ppm=int(self.get_parameter('map_ppm').value),
                map_start=map_start,
                map_qr=map_qr,
                map_qr_size=float(
                    self.get_parameter('map_qr_size').value),
                map_markers=park_markers)
            start = map_start
        else:
            self.world = World(
                size_m=float(self.get_parameter('size_m').value),
                ppm=int(self.get_parameter('ppm').value),
                near=float(self.get_parameter('near').value),
                far=float(self.get_parameter('far').value),
                lateral_span=float(self.get_parameter('lateral_span').value),
                camera_w=int(self.get_parameter('width').value),
                camera_h=int(self.get_parameter('height').value),
                qr_matrix=qr_matrix)
            start = Pose2D(
                float(self.get_parameter('start_x').value),
                float(self.get_parameter('start_y').value),
                float(self.get_parameter('start_yaw').value))
        self.car = SimCar(
            start,
            max_linear=float(self.get_parameter('max_linear').value),
            max_angular=float(self.get_parameter('max_angular').value))

        self.camera_rate = max(float(self.get_parameter('camera_rate').value), 1.0)
        self.scan_rate = max(float(self.get_parameter('scan_rate').value), 1.0)
        self.physics_rate = max(float(self.get_parameter('physics_rate').value), 5.0)
        self.odom_rate = max(float(self.get_parameter('odom_rate').value), 1.0)
        self.rays = max(int(self.get_parameter('rays').value), 30)
        self.max_range = float(self.get_parameter('max_range').value)
        self.range_noise = max(float(self.get_parameter('range_noise').value), 0.0)
        self.overview_rate = max(
            float(self.get_parameter('overview_rate').value), 0.5)
        self.overview_size = max(int(self.get_parameter('overview_size').value), 120)
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.camera_frame = str(self.get_parameter('camera_frame').value)

        self._cmd = (0.0, 0.0)
        self._last_v = 0.0
        self._last_w = 0.0
        self._last_time = time.monotonic()
        self._last_collision_log = 0.0

        self.pub_image = self.create_publisher(
            Image, str(self.get_parameter('camera_topic').value),
            qos_profile_sensor_data)
        self.pub_depth = self.create_publisher(
            Image, str(self.get_parameter('depth_topic').value),
            qos_profile_sensor_data)
        self.pub_scan = self.create_publisher(
            LaserScan, str(self.get_parameter('scan_topic').value),
            qos_profile_sensor_data)
        self.pub_odom = self.create_publisher(
            Odometry, str(self.get_parameter('odom_topic').value), 10)
        self.pub_pose = self.create_publisher(String, '/sim/pose', 10)
        # 全景用 RELIABLE（默认 QoS），否则 web_video_server 的订阅收不到
        self.pub_overview = self.create_publisher(
            Image, str(self.get_parameter('overview_topic').value), 10)
        self.tf = TransformBroadcaster(self)

        self.create_subscription(
            Twist, str(self.get_parameter('cmd_topic').value),
            self.on_cmd, 10)
        self.create_subscription(Bool, '/sim/reset', self.on_reset, 10)
        # auto_loop 用：任务结束后复位整个流程（仿真车 + 任务状态机 + 巡线）
        self.pub_mission_reset = self.create_publisher(
            Bool, '/mission/reset', 10)
        self.pub_line_enable = self.create_publisher(
            Bool, '/control/line_enable', 10)
        # 让 vision_detect 忘记“这个码已经报过”：墙上的码持续可见时
        # 它不会重发，自动循环就会停在第二轮（实车不会有节点发这个）。
        self.pub_qr_clear = self.create_publisher(
            Bool, '/perception/qr_clear', 10)
        self.create_subscription(
            String, '/mission/status', self.on_mission_status, 10)

        self.debug_stats = bool(self.get_parameter('debug_stats').value)
        self.auto_loop = bool(self.get_parameter('auto_loop').value)
        self.loop_delay = max(float(self.get_parameter('loop_delay').value), 0.0)
        self._done_since = None
        self._loop_line_at = 0.0
        self._stats = {'physics': 0, 'camera': 0, 'scan': 0, 'odom': 0}
        self._cam_ms = 0.0
        self._cam_parts = (0.0,) * 7
        self._stats_t = time.monotonic()

        self.create_timer(1.0 / self.physics_rate, self.physics)
        self.create_timer(1.0 / self.camera_rate, self.publish_camera)
        self.create_timer(1.0 / self.scan_rate, self.publish_scan)
        self.create_timer(1.0 / self.odom_rate, self.publish_odom)
        self.create_timer(1.0 / self.overview_rate, self.publish_overview)
        self.create_timer(5.0, self._report_stats)
        self.create_timer(1.0, self._maybe_loop)

        scene = ('地图 %s (%.1fx%.1fm)' % (map_yaml, self.world.width_m,
                                          self.world.height_m)
                 if self.world.map_mode else '%.1fm 合成世界' % self.world.size_m)
        self.get_logger().info(
            '虚拟仿真启动：%s 起点(%.2f, %.2f, %.2f) 相机 %.0fx%.0f@%.0fHz '
            '二维码板=%s' % (
                scene, start.x, start.y, start.theta,
                self.world.camera_w, self.world.camera_h, self.camera_rate,
                self.qr_asset_name))

    # ------------------------------------------------------------------
    def _build_park_markers(self):
        """按 park_markers 里的航点名生成地图上的 PARK 码板。

        位置 = 航点坐标 + 沿航点朝向 park_marker_offset 米，
        与 1 号点下单码的贴法一致（码板在墙前约 0.6 m）：
        车对准航点朝向时，码板正好落在相机画面中央。
        """
        value = str(self.get_parameter('park_markers').value or '')
        names = [item.strip() for item in value.split(',') if item.strip()]
        if not names:
            return []
        wp_file = os.path.expanduser(
            str(self.get_parameter('waypoints_file').value or ''))
        if not wp_file or not os.path.exists(wp_file):
            self.get_logger().warning(
                'park_markers 已配置但航点文件不存在：%s' % wp_file)
            return []

        asset = str(self.get_parameter('park_marker_asset').value or 'park')
        matrix = QR_ASSETS.get(asset)
        if matrix is None:
            self.get_logger().warning(
                '未知 park_marker_asset=%r，回退 legacy' % asset)
            matrix = QR_ASSETS['legacy']
        offset = float(self.get_parameter('park_marker_offset').value)
        size = float(self.get_parameter('park_marker_size').value)

        try:
            import yaml
            with open(wp_file, 'r', encoding='utf-8') as handle:
                data = yaml.safe_load(handle) or {}
        except Exception as exc:
            self.get_logger().warning('航点文件解析失败：%s' % exc)
            return []
        waypoints = data.get('waypoints') or {}

        markers = []
        for name in names:
            item = waypoints.get(name)
            if not isinstance(item, dict):
                self.get_logger().warning('航点里没有 %s，跳过泊车码板' % name)
                continue
            x = float(item.get('x', 0.0))
            y = float(item.get('y', 0.0))
            yaw = float(item.get('yaw', 0.0))
            mx = x + math.cos(yaw) * offset
            my = y + math.sin(yaw) * offset
            markers.append((mx, my, size, matrix, 'PARK'))
            self.get_logger().info(
                '泊车码板 %s：航点(%.2f, %.2f, %.2f) -> 码板(%.2f, %.2f)' % (
                    name, x, y, yaw, mx, my))
        return markers

    def on_cmd(self, msg):
        self._cmd = (float(msg.linear.x), float(msg.angular.z))

    def on_reset(self, msg):
        if msg.data:
            self.car.reset()
            self._cmd = (0.0, 0.0)
            self.get_logger().info('仿真车已复位')

    def on_mission_status(self, msg):
        try:
            state = str(json.loads(msg.data).get('state', ''))
        except (ValueError, TypeError):
            return
        if state in ('DONE', 'FAILED'):
            if self._done_since is None:
                self._done_since = time.monotonic()
        else:
            self._done_since = None

    def _maybe_loop(self):
        """auto_loop：任务结束后等 loop_delay 秒，复位整车状态再跑一轮。"""
        if not self.auto_loop:
            return
        now = time.monotonic()
        if self._loop_line_at and now >= self._loop_line_at:
            # 等 mission_node 的 on_reset 先把它自己的 line_enable=false 发完，
            # 再恢复巡线，否则两条消息先后顺序不定，车会一直停着
            self._loop_line_at = 0.0
            self.pub_line_enable.publish(Bool(data=True))
        if self._done_since is None:
            return
        if now - self._done_since < self.loop_delay:
            return
        self._done_since = None
        self.on_reset(Bool(data=True))
        self.pub_mission_reset.publish(Bool(data=True))
        self.pub_qr_clear.publish(Bool(data=True))
        self._loop_line_at = now + 1.5
        self.get_logger().info('auto_loop：任务已结束，复位后重新跑一轮')

    # ------------------------------------------------------------------
    def _report_stats(self):
        now = time.monotonic()
        span = max(now - self._stats_t, 1e-3)
        self._stats_t = now
        stats = dict(self._stats)
        for key in self._stats:
            self._stats[key] = 0
        if not bool(self.get_parameter('debug_stats').value):
            return
        parts = self._cam_parts
        self.get_logger().info(
            'SIM STATS 5s: physics %.1f/s camera %.1f/s scan %.1f/s odom %.1f/s '
            'camera %.0fms = rnd %.0f stamp %.0f build %.0f pub %.0f '
            'drnd %.0f dbuild %.0f dpub %.0f' % (
                stats['physics'] / span, stats['camera'] / span,
                stats['scan'] / span, stats['odom'] / span, self._cam_ms,
                parts[0], parts[1], parts[2], parts[3],
                parts[4], parts[5], parts[6]))

    def physics(self):
        self._stats['physics'] += 1
        now = time.monotonic()
        dt = now - self._last_time
        self._last_time = now
        if dt <= 0.0:
            dt = 1.0 / self.physics_rate
        elif dt > 0.5:
            # 单线程 executor 里相机回调很重（RDK X5 上每帧 ~100ms），
            # 物理定时器会被推迟到 ~10Hz；此时若把 dt 强改成 1/50s，
            # 仿真车会变成 5~10 倍慢动作。真卡停后再按 0.5s 封顶。
            dt = 0.5

        before = Pose2D(self.car.pose.x, self.car.pose.y, self.car.pose.theta)
        v, w = self.car.step(self._cmd[0], self._cmd[1], dt)
        self._last_v, self._last_w = v, w

        if self.car.collides(self.world):
            self.car.pose = before
            self._cmd = (0.0, 0.0)
            self._last_v = self._last_w = 0.0
            if now - self._last_collision_log > 2.0:
                self._last_collision_log = now
                self.get_logger().warning('仿真车撞到障碍物，已停止')
        else:
            self.car.clamp_to_world(self.world)

    def publish_camera(self):
        self._stats['camera'] += 1
        t0 = time.monotonic()
        frame = self.world.render_camera(self.car.pose)
        t1 = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        t2 = time.monotonic()

        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = self.camera_frame
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'rgb8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        # 绝不能用 bytes 赋值：rclpy 会对 Sequence 做逐元素校验，
        # 921600 字节要 0.7 秒；array.array('B') 走快路径，约 1 ms
        msg.data = array.array('B', frame.tobytes())
        t3 = time.monotonic()
        self.pub_image.publish(msg)
        t4 = time.monotonic()

        depth = self.world.render_depth(self.car.pose).astype(np.float32)
        t5 = time.monotonic()
        depth_msg = Image()
        depth_msg.header.stamp = stamp
        depth_msg.header.frame_id = self.camera_frame
        depth_msg.height, depth_msg.width = depth.shape[:2]
        depth_msg.encoding = '32FC1'
        depth_msg.is_bigendian = 0
        depth_msg.step = depth_msg.width * 4
        depth_msg.data = array.array('B', depth.tobytes())
        t6 = time.monotonic()
        self.pub_depth.publish(depth_msg)
        t7 = time.monotonic()
        self._cam_ms = (t7 - t0) * 1000.0
        ms = lambda a, b: (b - a) * 1000.0
        self._cam_parts = (ms(t0, t1), ms(t1, t2), ms(t2, t3), ms(t3, t4),
                           ms(t4, t5), ms(t5, t6), ms(t6, t7))

    def publish_overview(self):
        """俯视全景：整张地图 + 橙色车体 + 蓝色相机视野。"""
        frame = self.world.render_overview(
            self.car.pose, size=self.overview_size)
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'rgb8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        msg.data = array.array('B', frame.tobytes())
        self.pub_overview.publish(msg)

    def publish_scan(self):
        self._stats['scan'] += 1
        ranges, angle_min, increment = self.world.scan(
            self.car.pose, rays=self.rays, max_range=self.max_range)
        if self.range_noise > 0.0:
            rng = np.random.default_rng(2026)
            noise = rng.normal(0.0, self.range_noise, len(ranges))
            ranges = [float(max(0.05, min(self.max_range, r + n)))
                      for r, n in zip(ranges, noise)]

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.base_frame
        msg.angle_min = angle_min
        msg.angle_max = angle_min + increment * (len(ranges) - 1)
        msg.angle_increment = increment
        msg.time_increment = 0.0
        msg.scan_time = 1.0 / self.scan_rate
        msg.range_min = 0.05
        msg.range_max = self.max_range
        msg.ranges = ranges
        msg.intensities = []
        self.pub_scan.publish(msg)

    def publish_odom(self):
        self._stats['odom'] += 1
        pose = self.car.pose
        stamp = self.get_clock().now().to_msg()

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.odom_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = pose.x
        msg.pose.pose.position.y = pose.y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.z = math.sin(pose.theta / 2.0)
        msg.pose.pose.orientation.w = math.cos(pose.theta / 2.0)
        msg.twist.twist.linear.x = self._last_v
        msg.twist.twist.angular.z = self._last_w
        self.pub_odom.publish(msg)

        self.tf.sendTransform(self._tf(self.map_frame, self.odom_frame,
                                       stamp, 0.0, 0.0, 0.0))
        self.tf.sendTransform(self._tf(self.odom_frame, self.base_frame,
                                       stamp, pose.x, pose.y, pose.theta))

        self.pub_pose.publish(String(data=json.dumps({
            'x': round(pose.x, 3),
            'y': round(pose.y, 3),
            'yaw': round(pose.theta, 3),
            'v': round(self._last_v, 3),
            'w': round(self._last_w, 3),
        }, ensure_ascii=False)))

    @staticmethod
    def _tf(parent, child, stamp, x, y, yaw):
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = parent
        transform.child_frame_id = child
        transform.transform.translation.x = float(x)
        transform.transform.translation.y = float(y)
        transform.transform.rotation.z = math.sin(yaw / 2.0)
        transform.transform.rotation.w = math.cos(yaw / 2.0)
        return transform


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = VirtualSim()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
