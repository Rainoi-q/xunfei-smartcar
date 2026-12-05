"""No-motion check: dual-line perception + line_follower enable gate.

Preconditions: vision_detect is running with vision_test.yaml (same dir;
image_topic=/test/image, line_mode=dual_white) and line_follower is running
with params.yaml (enable=false). NO arbiter / chassis is running, so
/cmd_vel_line goes nowhere -- the car cannot move.

  source ~/rosenv.sh
  ros2 run vision_detect vision_node --ros-args \
    --params-file ~/smartcar_ws/tools/joint_debug/vision_test.yaml &
  ros2 run line_follower line_follower_node --ros-args \
    --params-file ~/smartcar_ws/src/smartcar_bringup/config/params.yaml &
  sleep 3
  python3 ~/smartcar_ws/tools/joint_debug/line_gate_probe.py

Checks:
  1. disabled: centered corridor -> offset ~0.000, all /cmd_vel_line zero
  2. /control/line_enable true -> /cmd_vel_line has nonzero linear
  3. shifted corridor -> offset ~+0.250, angular turns right (negative)
  4. /control/line_enable false -> /cmd_vel_line zero again
"""
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float32


class Probe(Node):
    def __init__(self):
        super().__init__('line_gate_probe')
        self.bridge = CvBridge()
        self.pub_img = self.create_publisher(
            Image, '/test/image', qos_profile_sensor_data)
        self.pub_enable = self.create_publisher(
            Bool, '/control/line_enable', 10)
        self.offsets = []
        self.cmds = []
        self.debug_img = None
        self.create_subscription(Float32, '/perception/line', self.on_line, 10)
        self.create_subscription(Twist, '/cmd_vel_line', self.on_cmd, 10)
        self.create_subscription(
            Image, '/perception/debug_image', self.on_debug,
            qos_profile_sensor_data)

    def on_line(self, msg):
        self.offsets.append(float(msg.data))

    def on_cmd(self, msg):
        self.cmds.append((float(msg.linear.x), float(msg.angular.z)))

    def on_debug(self, msg):
        try:
            self.debug_img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            pass

    @staticmethod
    def frame(left, right):
        img = np.zeros((480, 640, 3), np.uint8)
        img[:, :] = (200, 120, 60)  # BGR: blue floor, high saturation
        cv2.line(img, (left, 479), (left, 300), (255, 255, 255), 18)
        cv2.line(img, (right, 479), (right, 300), (255, 255, 255), 18)
        return img

    def send_enable(self, value, seconds=0.6):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.pub_enable.publish(Bool(data=value))
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.1)

    def scenario(self, left, right, seconds=2.0):
        self.offsets.clear()
        self.cmds.clear()
        start = time.monotonic()
        while time.monotonic() - start < seconds:
            msg = self.bridge.cv2_to_imgmsg(
                self.frame(left, right), encoding='bgr8')
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_img.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.08)
        end = time.monotonic() + 0.4
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        vals = np.array([v for v in self.offsets], dtype=np.float64)
        vals = vals[np.isfinite(vals)]
        v = np.array([c[0] for c in self.cmds], dtype=np.float64)
        w = np.array([c[1] for c in self.cmds], dtype=np.float64)
        return vals, v, w


def main():
    rclpy.init()
    node = Probe()
    rclpy.spin_once(node, timeout_sec=1.5)
    failures = []

    def check(ok, label):
        print('  %s %s' % ('PASS' if ok else 'FAIL', label))
        if not ok:
            failures.append(label)

    print('== 1. disabled, centered corridor 260/380 ==')
    off, v, w = node.scenario(260, 380)
    print('  offsets n=%d median=%s |cmd| n=%d max_v=%s max_w=%s'
          % (len(off), '%.3f' % np.median(off) if len(off) else 'n/a',
             len(v), '%.4f' % np.max(np.abs(v)) if len(v) else 'n/a',
             '%.4f' % np.max(np.abs(w)) if len(w) else 'n/a'))
    check(len(off) > 5 and abs(float(np.median(off))) < 0.05,
          'offset ~0.000')
    check(len(v) > 5 and float(np.max(np.abs(v))) < 1e-6,
          'cmd_vel_line zero while disabled')

    print('== 2. enable line, centered corridor ==')
    node.send_enable(True)
    off, v, w = node.scenario(260, 380)
    print('  offsets n=%d median=%s |cmd| max_v=%.3f'
          % (len(off), '%.3f' % np.median(off) if len(off) else 'n/a',
             float(np.max(v)) if len(v) else 0.0))
    check(len(off) > 5 and abs(float(np.median(off))) < 0.05,
          'offset still ~0.000')
    check(len(v) > 5 and float(np.max(v)) > 0.05,
          'cmd_vel_line nonzero after enable')

    print('== 3. enable, corridor shifted right 340/460 ==')
    off, v, w = node.scenario(340, 460)
    med_off = float(np.median(off)) if len(off) else float('nan')
    med_w = float(np.median(w[v > 0.05])) if len(v) and np.any(v > 0.05) \
        else float('nan')
    print('  offsets median=%.3f median_w=%.3f' % (med_off, med_w))
    check(len(off) > 5 and abs(med_off - 0.25) < 0.06, 'offset ~+0.250')
    check(np.isfinite(med_w) and med_w < -0.05,
          'angular turns right for positive offset')

    print('== 4. disable again ==')
    node.send_enable(False)
    off, v, w = node.scenario(260, 380, seconds=1.2)
    check(len(v) > 5 and float(np.max(np.abs(v))) < 1e-6,
          'cmd_vel_line zero after disable')

    if node.debug_img is not None:
        cv2.imwrite('/tmp/vision_debug.jpg', node.debug_img)
        print('debug image saved %dx%d'
              % (node.debug_img.shape[1], node.debug_img.shape[0]))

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
