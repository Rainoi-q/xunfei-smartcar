"""给 AMCL 发初始位姿（等价 RViz 的 2D Pose Estimate）。

用法：
    python3 tools/set_initial_pose.py 0 0 0
    python3 tools/set_initial_pose.py 1.2 -0.5 90

参数是 map 坐标系下的 x(m) y(m) yaw(度)。车停在建图起点时用 0 0 0。
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node


def main():
    x = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
    y = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
    yaw = math.radians(float(sys.argv[3]) if len(sys.argv) > 3 else 0.0)

    rclpy.init()
    node = Node('set_initial_pose')
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    time.sleep(0.5)

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
    cov = [0.0] * 36
    cov[0] = 0.25
    cov[7] = 0.25
    cov[35] = 0.0685
    msg.pose.covariance = cov

    for _ in range(5):
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.2)
    print('已发布 /initialpose: x=%.2f y=%.2f yaw=%.0fdeg' % (x, y, math.degrees(yaw)))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
