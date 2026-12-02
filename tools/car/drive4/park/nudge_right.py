"""Small pure-vy strafe to the right in the parked position.

No forward/back motion. Guards on right side / rear / front wall. Publishes
zero-Twist on exit (chassis does not self-stop). Reports odom displacement.
usage: python3 -u nudge_right.py [right_m] [vy]
"""
import atexit
import math
import os
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry

TARGET = float(sys.argv[1]) if len(sys.argv) > 1 else 0.04
VY = -abs(float(sys.argv[2]) if len(sys.argv) > 2 else 0.30)

rclpy.init()
n = Node('nudge_right')
st = {'scan': None, 'ox': None, 'oy': None, 'oyaw': None}


def scb(m):
    st['scan'] = m


def ocb(m):
    p = m.pose.pose
    q = p.orientation
    st['ox'], st['oy'] = p.position.x, p.position.y
    st['oyaw'] = 2 * math.atan2(q.z, q.w)


n.create_subscription(LaserScan, '/scan', scb, qos_profile_sensor_data)
n.create_subscription(Odometry, '/odometry/filtered', ocb, qos_profile_sensor_data)
pub = n.create_publisher(Twist, '/cmd_vel', 10)


def _zero_exit(*_a):
    for _ in range(20):
        try:
            pub.publish(Twist())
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


def stop_pub(k=8):
    for _ in range(k):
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


t0 = time.time()
while time.time() - t0 < 10 and not (st['scan'] is not None and st['ox'] is not None):
    rclpy.spin_once(n, timeout_sec=0.05)
if st['scan'] is None or st['ox'] is None:
    print('NO_DATA', flush=True)
    sys.exit(1)
spin(0.4)
r25, r60 = front_raw()
L, R, rb = side_min(+1), side_min(-1), rear_min()
x0, y0, yaw0 = st['ox'], st['oy'], st['oyaw']
print('READY right_m=%.3f vy=%.2f raw25=%.3f L=%.2f R=%.2f rear=%.2f odom(%.3f,%.3f,%.1f)' % (
    TARGET, VY, r25, L, R, rb, x0, y0, math.degrees(yaw0)), flush=True)

moved = 0.0
for it in range(6):
    if moved >= TARGET - 0.005:
        break
    if R < 0.30 or rb < 0.25 or r60 < 0.09:
        print('GUARD_ABORT R=%.2f rear=%.2f raw60=%.2f' % (R, rb, r60), flush=True)
        break
    xa, ya, yawa = st['ox'], st['oy'], st['oyaw']
    tw = Twist()
    tw.linear.y = VY
    t1 = time.time()
    while time.time() - t1 < 0.30 and rclpy.ok():
        if side_min(-1) < 0.30 or rear_min() < 0.25:
            break
        pub.publish(tw)
        rclpy.spin_once(n, timeout_sec=0.01)
    stop_pub(6)
    spin(0.40)
    dx, dy = st['ox'] - xa, st['oy'] - ya
    dl = -dx * math.sin(yawa) + dy * math.cos(yawa)   # +left
    df = dx * math.cos(yawa) + dy * math.sin(yawa)
    dyaw = math.degrees(math.atan2(math.sin(st['oyaw'] - yawa), math.cos(st['oyaw'] - yawa)))
    moved += -dl
    r25, r60 = front_raw()
    L, R, rb = side_min(+1), side_min(-1), rear_min()
    print('PULSE %d moved_right=%.3f (fwd=%+.3f left=%+.3f dyaw=%+.2f) raw25=%.3f R=%.2f rear=%.2f odom(%.3f,%.3f,%.1f)' % (
        it, moved, df, dl, dyaw, r25, R, rb, st['ox'], st['oy'], math.degrees(st['oyaw'])), flush=True)
    spin(0.2)

dx, dy = st['ox'] - x0, st['oy'] - y0
dl = -dx * math.sin(yaw0) + dy * math.cos(yaw0)
print('END right=%.3f fwd=%+.3f L=%.2f R=%.2f odom(%.3f,%.3f,%.1f)' % (
    -dl, dx * math.cos(yaw0) + dy * math.sin(yaw0), side_min(+1), side_min(-1),
    st['ox'], st['oy'], math.degrees(st['oyaw'])), flush=True)
try:
    n.destroy_node()
except Exception:
    pass
try:
    rclpy.shutdown()
except Exception:
    pass
