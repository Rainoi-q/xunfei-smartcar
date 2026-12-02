"""Strafe right toward the taped bay, closed loop on the camera tape centre.

Only rightward (vy<0) pulses are used: the left side has an adjacent booth
panel close by. Stops when |e| <= 45 px or guards trip.

usage: python3 -u strafe_align.py [prefix]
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

PREFIX = sys.argv[1] if len(sys.argv) > 1 else '/tmp/sa'

rclpy.init()
n = Node('strafe_align')
st = {'scan': None, 'img': None, 'img_t': 0.0,
      'ox': None, 'oy': None, 'oyaw': None, 'oyaw0': None}


def scb(m):
    st['scan'] = m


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


def side_min(sign):
    m = st['scan']
    if m is None:
        return 9.0
    best = 9.0
    for i in range(len(m.ranges)):
        r = m.ranges[i]
        if not math.isfinite(r) or r < 0.16 or r > 2.5:
            continue
        a = m.angle_min + i * m.angle_increment
        a = math.atan2(math.sin(a), math.cos(a))
        if sign > 0:
            if not (math.radians(60) <= a <= math.radians(138)):
                continue
        else:
            if not (-math.radians(138) <= a <= -math.radians(60)):
                continue
        best = min(best, r)
    return best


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


def bay_e():
    if st['img'] is None or time.monotonic() - st['img_t'] > 0.7:
        return None, None
    img = decode_img(st['img'])
    d = find_bay(img)
    if d:
        return d['mx'] - 320.0, d
    return None, None


log = open('/tmp/strafe_align.log', 'w')


def plog(msg):
    print(msg, flush=True)
    log.write(msg + '\n')
    log.flush()


t0 = time.time()
while time.time() - t0 < 10 and not (st['scan'] is not None and st['ox'] is not None and st['img'] is not None):
    rclpy.spin_once(n, timeout_sec=0.05)
if st['scan'] is None or st['ox'] is None:
    print('NO_DATA', flush=True)
    sys.exit(1)
spin(0.4)
yaw0 = st['oyaw']
plog('READY odom(%.3f,%.3f,%.1f) raw25=%.3f L=%.2f R=%.2f' % (
    st['ox'], st['oy'], math.degrees(st['oyaw']), front_raw()[0],
    side_min(+1), side_min(-1)))

done = False
for it in range(10):
    e, d = bay_e()
    r25, r60 = front_raw()
    L, R = side_min(+1), side_min(-1)
    dyaw = math.degrees(math.atan2(math.sin(st['oyaw'] - yaw0), math.cos(st['oyaw'] - yaw0)))
    plog('IT %d e=%s raw25=%.3f raw60=%.3f L=%.2f R=%.2f dyaw=%+.1f odom(%.3f,%.3f,%.1f)' % (
        it, ('%+.0f' % e) if e is not None else 'none', r25, r60, L, R, dyaw,
        st['ox'], st['oy'], math.degrees(st['oyaw'])))
    if e is not None and abs(e) <= 22:
        done = True
        plog('CENTERED e=%+.0f' % e)
        break
    if e is None:
        if it == 0:
            sgn = -1.0
        else:
            plog('VISION_LOST')
            break
    else:
        sgn = -1.0 if e > 0 else 1.0
    if r60 < 0.32 or abs(dyaw) > 8.0 or (sgn < 0 and R < 0.35) or (sgn > 0 and L < 0.35):
        plog('GUARD_ABORT r60=%.2f L=%.2f R=%.2f dyaw=%+.1f' % (r60, L, R, dyaw))
        break
    x0, y0, y0aw = st['ox'], st['oy'], st['oyaw']
    tw = Twist()
    tw.linear.y = sgn * 0.32
    t1 = time.time()
    while time.time() - t1 < 0.28 and rclpy.ok():
        if front_raw()[1] < 0.32:
            break
        pub.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.01)
    stop_pub(6)
    spin(0.40)
    dx, dy = st['ox'] - x0, st['oy'] - y0
    df = dx * math.cos(y0aw) + dy * math.sin(y0aw)
    dl = -dx * math.sin(y0aw) + dy * math.cos(y0aw)
    dy2 = math.degrees(math.atan2(math.sin(st['oyaw'] - y0aw), math.cos(st['oyaw'] - y0aw)))
    plog('  PULSE fwd=%+.4f left=%+.4f dyaw=%+.2f' % (df, dl, dy2))

stop_pub(40)
r25, r60 = front_raw()
e, d = bay_e()
plog('END e=%s raw25=%.3f raw60=%.3f odom(%.3f,%.3f,%.1f)' % (
    ('%+.0f' % e) if e is not None else 'none', r25, r60,
    st['ox'], st['oy'], math.degrees(st['oyaw'])))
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
