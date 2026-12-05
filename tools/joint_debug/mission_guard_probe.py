"""No-motion competition flow + failure-guard check (mission_manager only).

Requires mission_manager running and NO waypoint_nav/nav2 subscribed to
/mission/nav_start, so nav_done is injected by this probe; nothing can move
the car (no cmd_vel consumer either).

  source ~/rosenv.sh
  ros2 run mission_manager mission_node --ros-args \
    --params-file ~/smartcar_ws/src/smartcar_bringup/config/params.yaml &
  sleep 3
  python3 ~/smartcar_ws/tools/joint_debug/mission_guard_probe.py

Checks:
  A. NAV_POINT1 -> WAIT_QR -> NAV_PROCESSING(dock_2) -> HOLD_DOCK(5s)
     -> NAV_POINT5(dock_5) -> HOLD_POINT5(5s) -> LINE_RUN; reset.
  B. Failure guard: nav failure -> FAILED; orders/QR are ignored (stay FAILED,
     no new nav_start) until reset.
  C. After reset the legacy order flow works again (NAVIGATING + nav_start).
"""
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class Probe(Node):
    def __init__(self):
        super().__init__('mission_guard_probe')
        self.states = []
        self.routes = []
        self.nav_active = []
        self.line_enable = []
        self.create_subscription(
            String, '/mission/state',
            lambda m: self.states.append((time.monotonic(), m.data)), 10)
        self.create_subscription(
            String, '/mission/nav_start',
            lambda m: self.routes.append((time.monotonic(), m.data)), 10)
        self.create_subscription(
            Bool, '/control/nav_active',
            lambda m: self.nav_active.append((time.monotonic(), bool(m.data))),
            10)
        self.create_subscription(
            Bool, '/control/line_enable',
            lambda m: self.line_enable.append((time.monotonic(), bool(m.data))),
            10)
        self.pub_start = self.create_publisher(String, '/mission/start', 10)
        self.pub_nav_done = self.create_publisher(Bool, '/mission/nav_done', 10)
        self.pub_order = self.create_publisher(String, '/mission/order', 10)
        self.pub_reset = self.create_publisher(Bool, '/mission/reset', 10)
        self.pub_qr = self.create_publisher(
            String, '/perception/qr_payload', 10)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def send(self, publisher, msg, seconds=1.2):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            publisher.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.1)

    def state(self):
        return self.states[-1][1] if self.states else ''

    def wait_state(self, want, timeout, note=''):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.state().split(' ')[0] == want:
                return True
        print('  !! timeout waiting for %s %s (last=%r)'
              % (want, note, self.state()))
        return False


def main():
    rclpy.init()
    node = Probe()
    failures = []

    def check(ok, label):
        print('  %s %s' % ('PASS' if ok else 'FAIL', label))
        if not ok:
            failures.append(label)

    node.spin_for(3.0)
    print('initial state:', repr(node.state()))
    node.send(node.pub_reset, Bool(data=True))
    node.spin_for(1.0)

    print('== A. full competition flow ==')
    node.send(node.pub_start, String(data='run'), seconds=2.0)
    check(node.wait_state('NAV_POINT1', 3.0), 'state NAV_POINT1')
    check(bool(node.routes) and node.routes[-1][1] == 'dock_1',
          'nav_start dock_1')
    check(bool(node.nav_active) and node.nav_active[-1][1],
          'nav_active true')

    node.send(node.pub_nav_done, Bool(data=True))
    check(node.wait_state('WAIT_QR', 3.0), 'state WAIT_QR')

    order = json.dumps({'order_id': 'T02', 'item': 'apple',
                        'category': 'food',
                        'destinations': ['dock_2']}, ensure_ascii=True)
    node.send(node.pub_order, String(data=order))
    check(node.wait_state('NAV_PROCESSING', 3.0), 'state NAV_PROCESSING')
    check(node.routes[-1][1] == 'dock_2', 'nav_start dock_2')
    check(node.nav_active[-1][1], 'nav_active true again')

    t0 = time.monotonic()
    node.send(node.pub_nav_done, Bool(data=True))
    check(node.wait_state('HOLD_DOCK', 3.0), 'state HOLD_DOCK')
    node.spin_for(2.0)
    check(node.state().split(' ')[0] == 'HOLD_DOCK', 'still holding at 2s')
    check(node.wait_state('NAV_POINT5', 6.0, 'after 5s hold'),
          'auto nav to point 5')
    check(node.routes[-1][1] == 'dock_5', 'nav_start dock_5')
    print('  hold took %.1fs' % (time.monotonic() - t0))

    node.send(node.pub_nav_done, Bool(data=True))
    check(node.wait_state('HOLD_POINT5', 3.0), 'state HOLD_POINT5')
    check(node.wait_state('LINE_RUN', 7.0, 'after 5s wait'), 'state LINE_RUN')
    check(bool(node.line_enable) and node.line_enable[-1][1],
          'line_enable true at LINE_RUN')
    check(not node.nav_active[-1][1], 'nav_active false at line')

    node.send(node.pub_reset, Bool(data=True))
    node.spin_for(1.5)
    check(node.state().split(' ')[0] == 'IDLE', 'state IDLE after reset')
    check(not node.line_enable[-1][1], 'line_enable false after reset')

    print('== B. failure guard: orders/QR ignored until reset ==')
    node.send(node.pub_start, String(data='run'), seconds=1.5)
    check(node.wait_state('NAV_POINT1', 3.0), 'run restarted')
    node.send(node.pub_nav_done, Bool(data=False))
    check(node.wait_state('FAILED', 3.0), 'state FAILED on nav failure')
    routes_before = len(node.routes)
    nav_before = node.nav_active[-1][1] if node.nav_active else None
    node.send(node.pub_order, String(data=order), seconds=2.0)
    node.send(node.pub_qr, String(data='door_3'), seconds=1.0)
    node.spin_for(1.0)
    check(node.state().split(' ')[0] == 'FAILED', 'stays FAILED after order/QR')
    check(len(node.routes) == routes_before, 'no new nav_start after FAILED')
    check(node.nav_active[-1][1] == nav_before and not nav_before,
          'nav_active stays false after FAILED')

    node.send(node.pub_reset, Bool(data=True))
    node.spin_for(1.5)
    check(node.state().split(' ')[0] == 'IDLE', 'state IDLE after guard reset')

    print('== C. reset restores legacy order flow ==')
    node.send(node.pub_order, String(data=order), seconds=2.0)
    check(node.wait_state('NAVIGATING', 4.0), 'legacy state NAVIGATING')
    check(node.routes[-1][1] == 'dock_2', 'legacy nav_start dock_2')
    check(node.nav_active[-1][1], 'legacy nav_active true')
    node.send(node.pub_reset, Bool(data=True))
    node.spin_for(1.0)

    print()
    print('states over time:')
    first = node.states[0][0] if node.states else 0.0
    for stamp, text in node.states:
        print('  %7.2f  %s' % (stamp - first, text))
    print('routes:', [r for _, r in node.routes])
    print('nav_active:', [v for _, v in node.nav_active])
    print('line_enable:', [v for _, v in node.line_enable])
    print()
    node.destroy_node()
    rclpy.shutdown()
    if failures:
        print('RESULT: FAIL (%d)' % len(failures))
        for item in failures:
            print('  -', item)
        sys.exit(1)
    print('RESULT: PASS')
    sys.exit(0)


if __name__ == '__main__':
    main()
