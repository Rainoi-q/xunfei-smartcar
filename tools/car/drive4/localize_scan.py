"""用一帧 /scan 在 WHEELTEC 地图上做全局搜索，找出车的真实位姿 (map 系)。

用法:
  python3 localize_scan.py          # 只搜索并画图
  python3 localize_scan.py set      # 搜索后把最优位姿发给 /initialpose
"""
import math
import sys
import time

import cv2
import numpy as np
import rclpy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

MAP_YAML = '/home/wheeltec/wheeltec_ros2/install/wheeltec_nav2/share/wheeltec_nav2/map/WHEELTEC.yaml'


class Grab(Node):
    def __init__(self):
        super().__init__('localize_scan')
        self.scan = None
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def cb(self, msg):
        if self.scan is None:
            self.scan = msg


def draw(base, pts, pose, res, ox, oy, H, W, path, label):
    x, y, yaw = pose
    scale = 6
    canvas = cv2.resize(cv2.cvtColor(base, cv2.COLOR_GRAY2BGR),
                        (W * scale, H * scale), interpolation=cv2.INTER_NEAREST)
    c, s = math.cos(yaw), math.sin(yaw)
    world = pts @ np.array([[c, s], [-s, c]]) + np.array([x, y])
    for wx, wy in world:
        px = int(round(((wx - ox) / res) * scale))
        py = int(round(((H - 1) - (wy - oy) / res) * scale))
        if 0 <= px < W * scale and 0 <= py < H * scale:
            cv2.circle(canvas, (px, py), 3, (0, 0, 255), -1)
    px = int(round(((x - ox) / res) * scale))
    py = int(round(((H - 1) - (y - oy) / res) * scale))
    cv2.circle(canvas, (px, py), 6, (0, 200, 0), -1)
    cv2.line(canvas, (px, py), (int(px + math.cos(yaw) * 25), int(py - math.sin(yaw) * 25)),
             (0, 200, 0), 3)
    cv2.putText(canvas, label, (8, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 128, 255), 2)
    cv2.imwrite(path, canvas)
    print('saved', path)


def main():
    publish = len(sys.argv) > 1 and sys.argv[1] == 'set'
    rclpy.init()
    node = Grab()
    t0 = time.time()
    while node.scan is None and time.time() - t0 < 10.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    msg = node.scan
    if msg is None:
        print('NO_SCAN'); return
    # 等静态 TF（laser 等 latched transform）到达，否则第一次 lookup 会报 frame 不存在
    t1 = time.time()
    while time.time() - t1 < 1.5:
        rclpy.spin_once(node, timeout_sec=0.1)

    n = len(msg.ranges)
    idx = np.arange(0, n, 2)
    r = np.asarray(msg.ranges, dtype=np.float32)[idx]
    a = msg.angle_min + idx * msg.angle_increment
    # 0.22 而不是 0.15：min_range=0.10 后 ±90° 0.10~0.20m 是车身自身回波，
    # 带进匹配会把最优位姿往墙边拉。
    ok = np.isfinite(r) & (r > 0.22) & (r < 8.0)
    r, a = r[ok], a[ok]
    pts = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)

    # laser -> base_link
    try:
        tf = node.tf_buffer.lookup_transform('base_link', msg.header.frame_id, rclpy.time.Time())
        dx = tf.transform.translation.x
        dy = tf.transform.translation.y
        ly = 2 * math.atan2(tf.transform.rotation.z, tf.transform.rotation.w)
        c, s = math.cos(ly), math.sin(ly)
        pts = pts @ np.array([[c, s], [-s, c]]) + np.array([dx, dy])
    except Exception as exc:
        print('WARN tf', exc)

    with open(MAP_YAML) as f:
        meta = yaml.safe_load(f)
    img = meta['image']
    pgm_path = img if img.startswith('/') else MAP_YAML.rsplit('/', 1)[0] + '/' + img
    pgm = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
    H, W = pgm.shape
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])

    free = pgm > 240
    occ = pgm < 100
    # 距离变换：每个格子到最近障碍格的距离（单位：格）
    dist = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5)

    ys, xs = np.nonzero(free)
    step = max(1, len(xs) // 1600)
    xs, ys = xs[::step], ys[::step]
    wx = (xs + 0.5) * res + ox
    wy = ((H - 1 - ys) + 0.5) * res + oy

    yaws = np.arange(0.0, 2 * math.pi, math.pi / 18.0)  # 36 个朝向
    best = []
    for yaw in yaws:
        c, s = math.cos(yaw), math.sin(yaw)
        rot = pts @ np.array([[c, s], [-s, c]])
        for i in range(len(wx)):
            xw = wx[i] + rot[:, 0]
            yw = wy[i] + rot[:, 1]
            cc = ((xw - ox) / res).astype(np.int32)
            rr = (H - 1 - (yw - oy) / res).astype(np.int32)
            inb = (cc >= 0) & (cc < W) & (rr >= 0) & (rr < H)
            if inb.mean() < 0.85:
                continue
            score = float(dist[rr[inb], cc[inb]].mean() * res)
            best.append((score, float(wx[i]), float(wy[i]), float(yaw)))

    best.sort(key=lambda t: t[0])
    print('scan_points=%d candidates=%d' % (len(pts), len(best)))
    for sc, x, y, yaw in best[:5]:
        print('  score=%.3fm  x=%.2f y=%.2f yaw=%.1fdeg' % (sc, x, y, math.degrees(yaw)))

    if not best:
        print('NO_MATCH')
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(3)
    sc, x, y, yaw = best[0]
    draw(pgm, pts, (x, y, yaw), res, ox, oy, H, W, '/tmp/match_overlay.png',
         'best %.3fm x=%.2f y=%.2f yaw=%.0f' % (sc, x, y, math.degrees(yaw)))

    # 匹配分数 >5cm 说明扫描和地图对不上（车不在场地/被搬动），
    # 这时发 initialpose 会把 AMCL 拉到错误位置——之前的实跑就是这样丢的。
    if publish and sc > 0.05:
        print('BAD_MATCH score=%.3fm refuse initialpose (car off-map?)' % sc, flush=True)
        node.destroy_node()
        rclpy.shutdown()
        sys.exit(2)

    if publish:
        pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        p = PoseWithCovarianceStamped()
        p.header.frame_id = 'map'
        p.header.stamp = node.get_clock().now().to_msg()
        p.pose.pose.position.x = x
        p.pose.pose.position.y = y
        p.pose.pose.orientation.z = math.sin(yaw / 2.0)
        p.pose.pose.orientation.w = math.cos(yaw / 2.0)
        p.pose.covariance[0] = 0.25
        p.pose.covariance[7] = 0.25
        p.pose.covariance[35] = 0.07
        for _ in range(5):
            p.header.stamp = node.get_clock().now().to_msg()
            pub.publish(p)
            rclpy.spin_once(node, timeout_sec=0.2)
        print('published /initialpose x=%.2f y=%.2f yaw=%.1fdeg' % (x, y, math.degrees(yaw)))

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
