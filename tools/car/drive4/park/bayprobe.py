"""Read-only bay probe: lidar wall fit + tape detection.

usage: python3 -u bayprobe.py [snap_prefix]
"""
import math
import sys
import time

import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Image
from nav_msgs.msg import Odometry

sys.path.insert(0, '/tmp')
from detect_bay4 import find_bay

PREFIX = sys.argv[1] if len(sys.argv) > 1 else '/tmp/bp'

rclpy.init()
n = Node('bayprobe')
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


def spin(sec):
    t0 = time.time()
    while time.time() - t0 < sec and rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.02)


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


def wall_fit(span=math.radians(55), rmin=0.30, rmax=2.2):
    m = st['scan']
    if m is None:
        return None
    pts = []
    for i in range(len(m.ranges)):
        r = m.ranges[i]
        if not math.isfinite(r) or r < max(0.02, m.range_min - 0.005) or r > rmax:
            continue
        a = m.angle_min + i * m.angle_increment
        a = math.atan2(math.sin(a), math.cos(a))
        if abs(a) > span:
            continue
        x, y = r * math.cos(a), r * math.sin(a)
        if x < rmin:
            continue
        pts.append((x, y))
    if len(pts) < 40:
        return None
    P = np.array(pts)
    rng = np.random.default_rng(7)
    best = None
    for _ in range(500):
        i, j = rng.integers(0, len(P), 2)
        d = P[j] - P[i]
        L = float(np.hypot(*d))
        if L < 0.30:
            continue
        u = d / L
        nv = np.array([-u[1], u[0]])
        dist = np.abs((P - P[i]) @ nv)
        inl = dist <= 0.025
        cnt = int(inl.sum())
        if best is None or cnt > best[0]:
            best = (cnt, inl)
    if best is None or best[0] < 25:
        return None
    inl = best[1]
    Q = P[inl]
    c = Q.mean(axis=0)
    A = Q - c
    # principal direction
    w, V = np.linalg.eigh(A.T @ A)
    u = V[:, np.argmax(w)]
    nv = np.array([-u[1], u[0]])
    if nv @ c > 0:
        nv = -nv
    d = -nv
    eps = math.atan2(d[1], d[0])
    rms = float(np.sqrt(np.mean(((Q - c) @ nv) ** 2)))
    return {'n': int(inl.sum()), 'c': c, 'u': u, 'eps': eps,
            'dist': float(-(nv @ c)), 'rms': rms}


t0 = time.time()
while time.time() - t0 < 10 and not (st['scan'] is not None and st['ox'] is not None):
    rclpy.spin_once(n, timeout_sec=0.05)
spin(0.4)
r25, r60 = front_raw()
wf = wall_fit()
if wf:
    print('WALL n=%d dist=%.3f rms=%.3f eps=%+.1fdeg  centroid=(%.2f,%.2f)' % (
        wf['n'], wf['dist'], wf['rms'], math.degrees(wf['eps']),
        wf['c'][0], wf['c'][1]), flush=True)
else:
    print('WALL none', flush=True)
img = None
t1 = time.time()
while time.time() - t1 < 3 and (st['img'] is None or time.monotonic() - st['img_t'] > 0.5):
    rclpy.spin_once(n, timeout_sec=0.05)
if st['img'] is not None:
    img = decode_img(st['img'])
    d = find_bay(img, PREFIX + '_dbg.jpg')
    if d:
        e = d['mx'] - 320.0
        print('BAY mx=%.0f e=%+.0f slope=%+.4f y=%d span=%d..%d nL=%d nR=%d' % (
            d['mx'], e, d['slope'], d['y_edge'], d['x0'], d['x1'],
            d.get('nL', -1), d.get('nR', -1)), flush=True)
    else:
        print('BAY none', flush=True)
    cv2.imwrite(PREFIX + '.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 90])
print('PROBE raw25=%.3f raw60=%.3f odom(%.3f,%.3f,%.1f)' % (
    r25, r60, st['ox'], st['oy'], math.degrees(st['oyaw'])), flush=True)
try:
    n.destroy_node()
except Exception:
    pass
try:
    rclpy.shutdown()
except Exception:
    pass
