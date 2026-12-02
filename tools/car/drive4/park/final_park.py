"""Camera-assisted final approach into the taped bay.

Assumes the car starts squared at ~1.0 m from the booth wall (squareup.py).
Steering model measured on this chassis: vy (with vx) acts as a yaw actuator,
~0.96 rad/s per unit vy (vy+ = CCW, vy- = CW). Pure vy/wz without vx do nothing.

Loop: lidar wall heading (eps) keeps the car square; camera tape centre (e)
trims lateral error while the tape is visible (raw25 ~0.78..1.15); below the
vision window the last heading is held; hard stop at RAW_STOP.

usage: python3 -u final_park.py [prefix]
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

PREFIX = sys.argv[1] if len(sys.argv) > 1 else '/tmp/final'
RAW_STOP = 0.20
RAW_HARD = 0.15
K_E = 1.2          # px -> yaw cmd gain (e/580 px/m)
K_PSI = 0.6        # rad -> yaw cmd gain
VY_PER_W = 0.96    # rad/s per unit vy (measured)
VY_MAX = 0.05
VISION_MIN_RAW = 0.82   # refuse to cross this without ever seeing the tape

rclpy.init()
n = Node('final_park')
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


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


log = open('/tmp/final_park.log', 'w')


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

e_hist = []          # recent (mx-320) values
eps_last = None
eps_t = 0.0
yaw_ref = None
seen_tape = False
abort = None
last_img_eval = 0.0

for it in range(70):
    r25, r60 = front_raw()
    if r25 <= RAW_STOP:
        break
    if r60 <= 0.16:
        abort = 'FRONT_GUARD'
        break
    if r25 < VISION_MIN_RAW and not seen_tape and not e_hist:
        abort = 'NO_VISION'
        break

    wf = wall_fit()
    if wf:
        eps_last, eps_t = wf[0], time.monotonic()

    # camera: evaluate at most every 0.9 s
    if time.monotonic() - last_img_eval > 0.9 and st['img'] is not None \
            and time.monotonic() - st['img_t'] < 0.6:
        last_img_eval = time.monotonic()
        d = find_bay(decode_img(st['img']))
        if d:
            e_hist.append(d['mx'] - 320.0)
            e_hist = e_hist[-3:]
            seen_tape = True

    # steering decision
    eps_use = eps_last if (eps_last is not None and time.monotonic() - eps_t < 1.5) else 0.0
    e_use = float(np.median(e_hist)) if e_hist else None
    if r25 > 0.80 and e_use is not None:
        omega = -K_E * (e_use / 580.0) + K_PSI * eps_use
    else:
        omega = K_PSI * eps_use
    vy = clamp(omega / VY_PER_W, -VY_MAX, VY_MAX)
    if vy != 0.0 and abs(vy) < 0.008:
        vy = 0.008 if vy > 0 else -0.008

    if r25 > 0.50:
        vx, pc = 0.12, 0.30
    elif r25 > 0.32:
        vx, pc = 0.12, 0.24
    else:
        vx, pc = 0.12, 0.16

    wz = 0.0
    if r25 < 0.36:
        if yaw_ref is None:
            yaw_ref = st['oyaw']
        wz = clamp(1.2 * wrap(yaw_ref - st['oyaw']), -0.10, 0.10)

    if it % 2 == 0:
        plog('IT %d raw25=%.3f raw60=%.3f eps=%s e=%s vy=%+.3f vx=%.2f wz=%+.2f odom(%.3f,%.3f,%.1f)' % (
            it, r25, r60,
            ('%+.1f' % math.degrees(eps_use)) if eps_last is not None else 'none',
            ('%+.0f' % e_use) if e_use is not None else 'none',
            vy, vx, wz, st['ox'], st['oy'], math.degrees(st['oyaw'])))

    tw = Twist()
    tw.linear.x = float(vx)
    tw.linear.y = float(vy)
    tw.angular.z = float(wz)
    t1 = time.time()
    while time.time() - t1 < pc and rclpy.ok():
        r25c, _ = front_raw()
        if r25c <= RAW_STOP:
            break
        pub.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.01)
    stop_pub(6)
    spin(0.22)

stop_pub(10)
spin(0.4)

r25, r60 = front_raw()
wf = wall_fit()
e_final = float(np.median(e_hist)) if e_hist else None
plog('FINAL raw25=%.3f raw60=%.3f abort=%s eps=%s e=%s n_e=%d odom(%.3f,%.3f,%.1f)' % (
    r25, r60, str(abort),
    ('%+.1f' % math.degrees(wf[0])) if wf else 'none',
    ('%+.0f' % e_final) if e_final is not None else 'none', len(e_hist),
    st['ox'], st['oy'], math.degrees(st['oyaw'])))
ok = abort is None and r25 <= 0.30 and (e_final is None or abs(e_final) <= 90)
plog('PARK_OK=%s' % ('YES' if ok else 'NO'))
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
