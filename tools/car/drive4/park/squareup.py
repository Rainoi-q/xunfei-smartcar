"""Square the car to the booth wall and set the standoff distance using the
lidar wall fit as heading truth (odom yaw is not trusted here).

Loop: fit wall -> pulse (reverse/forward arc or straight) -> refit.
Target: |eps| <= 2.5 deg and raw25 in [0.92, 1.10], with a camera check.

usage: python3 -u squareup.py [prefix]
"""
import atexit
import math
import os
import signal
import sys
import time

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, Image
from nav_msgs.msg import Odometry

sys.path.insert(0, '/tmp')
from detect_bay4 import find_bay

PREFIX = sys.argv[1] if len(sys.argv) > 1 else '/tmp/su'
EPS_TOL = math.radians(2.5)
RAW_LO, RAW_HI = 0.92, 1.10

rclpy.init()
n = Node('squareup')
st = {'scan': None, 'scan_t': 0.0, 'img': None, 'img_t': 0.0,
      'ox': None, 'oy': None, 'oyaw': None}


def scb(m):
    st['scan'] = m
    st['scan_t'] = time.monotonic()


def icb(m):
    st['img'] = m
    st['img_t'] = time.monotonic()


def ocb(m):
    p = m.pose.pose
    q = p.orientation
    st['ox'], st['oy'] = p.position.x, p.position.y
    st['oyaw'] = 2 * math.atan2(q.z, q.w)


n.create_subscription(LaserScan, '/scan', scb, qos_profile_sensor_data)
n.create_subscription(Image, '/camera/color/image_raw', icb, qos_profile_sensor_data)
n.create_subscription(Odometry, '/odometry/filtered', ocb, qos_profile_sensor_data)
pub = n.create_publisher(Twist, '/cmd_vel', 10)


def _zero_exit(*_a):
    for _ in range(60):
        try:
            pub.publish(Twist())
            rclpy.spin_once(n, timeout_sec=0.02)
        except Exception:
            break
    os._exit(0)


atexit.register(lambda: [pub.publish(Twist()) for _ in range(6)])
signal.signal(signal.SIGTERM, _zero_exit)
signal.signal(signal.SIGINT, _zero_exit)


def spin(sec):
    t0 = time.time()
    while time.time() - t0 < sec and rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.015)


def stop_pub(k=40):
    # 底盘不会在 cmd_vel 停发时自停；实测 6 帧零速(0.12 s)不足，
    # 统一至少 40 帧（约 0.8 s）零速流再继续/退出。
    for _ in range(max(int(k), 40)):
        try:
            pub.publish(Twist())
            rclpy.spin_once(n, timeout_sec=0.02)
        except Exception:
            break


def front_raw():
    m = st['scan']
    if m is None:
        return 9.0, 9.0
    raw25 = raw60 = 9.0
    for i in range(len(m.ranges)):
        r = m.ranges[i]
        if not math.isfinite(r) or r < max(0.02, m.range_min - 0.005) or r > 6.0:
            continue
        a = m.angle_min + i * m.angle_increment
        a = math.atan2(math.sin(a), math.cos(a))
        aa = abs(a)
        if 1.36 < aa < 2.18 and r < 0.24:
            continue
        axl = r * math.cos(a)
        ayl = abs(r * math.sin(a))
        if -0.19 <= axl <= 0.035 and ayl <= 0.135:
            continue
        if aa <= math.radians(60):
            raw60 = min(raw60, r)
        if aa <= math.radians(25):
            raw25 = min(raw25, r)
    return raw25, raw60


def rear_min():
    m = st['scan']
    if m is None:
        return 9.0
    vals = []
    for i in range(len(m.ranges)):
        r = m.ranges[i]
        if not math.isfinite(r) or r < 0.20 or r > 2.5:
            continue
        a = m.angle_min + i * m.angle_increment
        a = math.atan2(math.sin(a), math.cos(a))
        if abs(a) < math.radians(138):
            continue
        vals.append(r)
    return float(min(vals)) if len(vals) >= 6 else 9.0


def wall_fit():
    m = st['scan']
    if m is None:
        return None
    pts = []
    for i in range(len(m.ranges)):
        r = m.ranges[i]
        if not math.isfinite(r) or r < max(0.02, m.range_min - 0.005) or r > 2.2:
            continue
        a = m.angle_min + i * m.angle_increment
        a = math.atan2(math.sin(a), math.cos(a))
        if abs(a) > math.radians(55):
            continue
        x, y = r * math.cos(a), r * math.sin(a)
        if x < 0.30:
            continue
        pts.append((x, y))
    if len(pts) < 40:
        return None
    P = np.array(pts)
    rng = np.random.default_rng(7)
    best = None
    for _ in range(400):
        i, j = rng.integers(0, len(P), 2)
        d = P[j] - P[i]
        L = float(np.hypot(*d))
        if L < 0.30:
            continue
        u = d / L
        nv = np.array([-u[1], u[0]])
        inl = np.abs((P - P[i]) @ nv) <= 0.025
        cnt = int(inl.sum())
        if best is None or cnt > best[0]:
            best = (cnt, inl)
    if best is None or best[0] < 30:
        return None
    Q = P[best[1]]
    c = Q.mean(axis=0)
    A = Q - c
    w, V = np.linalg.eigh(A.T @ A)
    u = V[:, np.argmax(w)]
    nv = np.array([-u[1], u[0]])
    if nv @ c > 0:
        nv = -nv
    d = -nv
    return math.atan2(d[1], d[0]), float(-(nv @ c)), int(best[0])


def decode_img(m):
    h, w = m.height, m.width
    buf = np.frombuffer(m.data, np.uint8)
    enc = (m.encoding or '').lower()
    if enc in ('yuv422_yuy2', 'yuyv', 'yuv422'):
        return cv2.cvtColor(buf.reshape(h, w, 2), cv2.COLOR_YUV2BGR_YUY2)
    if enc == 'rgb8':
        return buf.reshape(h, w, 3)[:, :, ::-1].copy()
    if enc == 'bgr8':
        return buf.reshape(h, w, 3).copy()
    return buf.reshape(h, w, 3).copy()


def bay_detect():
    if st['img'] is None or time.monotonic() - st['img_t'] > 0.6:
        return None
    return find_bay(decode_img(st['img']))


def pulse(vx, vy, wz, sec):
    tw = Twist()
    tw.linear.x = float(vx)
    tw.linear.y = float(vy)
    tw.angular.z = float(wz)
    t0 = time.time()
    while time.time() - t0 < sec and rclpy.ok():
        pub.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.01)
    stop_pub(6)
    spin(0.30)


t0 = time.time()
while time.time() - t0 < 10 and not (st['scan'] is not None and st['ox'] is not None and st['img'] is not None):
    rclpy.spin_once(n, timeout_sec=0.05)
if st['scan'] is None or st['ox'] is None:
    print('NO_DATA', flush=True)
    sys.exit(1)
spin(0.4)

log = open('/tmp/squareup.log', 'w')


def plog(msg):
    print(msg, flush=True)
    log.write(msg + '\n')
    log.flush()


for it in range(24):
    r25, r60 = front_raw()
    wf = wall_fit()
    if wf is None:
        plog('ITER %d NO_WALL raw25=%.3f odom(%.3f,%.3f,%.1f)' % (
            it, r25, st['ox'], st['oy'], math.degrees(st['oyaw'])))
        break
    eps = wf[0]
    epsd = math.degrees(eps)
    plog('ITER %d eps=%+.1f raw25=%.3f raw60=%.3f wall=%.2f n=%d odom(%.3f,%.3f,%.1f)' % (
        it, epsd, r25, r60, wf[1], wf[2], st['ox'], st['oy'], math.degrees(st['oyaw'])))
    if abs(eps) <= EPS_TOL and RAW_LO <= r25 <= RAW_HI:
        plog('SQUARED eps=%+.1f raw25=%.3f' % (epsd, r25))
        break
    if abs(eps) > EPS_TOL:
        # need CW (eps<0) or CCW (eps>0) correction
        if eps < 0:
            if r25 < 1.02:
                act = 'rev_cw'
                pulse(-0.12, 0.0, -0.32, 0.45)
            else:
                act = 'fwd_cw'
                pulse(0.12, 0.0, -0.32, 0.45)
        else:
            if r25 < 1.12:
                act = 'rev_ccw'
                pulse(-0.12, 0.0, 0.18, 0.35)
            else:
                act = 'fwd_ccw'
                pulse(0.10, 0.0, 0.18, 0.30)
        plog('  -> %s' % act)
    else:
        if r25 < RAW_LO:
            plog('  -> rev_straight')
            pulse(-0.12, 0.0, 0.0, 0.45)
        else:
            plog('  -> fwd_straight')
            pulse(0.10, 0.0, 0.0, 0.30)

r25, r60 = front_raw()
wf = wall_fit()
plog('END raw25=%.3f eps=%s odom(%.3f,%.3f,%.1f)' % (
    r25, ('%+.1f' % math.degrees(wf[0])) if wf else 'none',
    st['ox'], st['oy'], math.degrees(st['oyaw'])))
d = bay_detect()
if d:
    plog('BAY mx=%.0f e=%+.0f slope=%+.4f y=%d span=%d..%d' % (
        d['mx'], d['mx'] - 320.0, d['slope'], d['y_edge'], d['x0'], d['x1']))
else:
    plog('BAY none')
if st['img'] is not None:
    img = decode_img(st['img'])
    cv2.imwrite(PREFIX + '.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 90])
    find_bay(img, PREFIX + '_dbg.jpg')
log.close()
try:
    n.destroy_node()
except Exception:
    pass
try:
    rclpy.shutdown()
except Exception:
    pass
