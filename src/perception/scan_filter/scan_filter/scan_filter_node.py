"""雷达回波过滤节点。

订阅：
    /scan           原始雷达（LSN10P）

发布：
    /scan_filtered  把量程 < min_range 的回波置为 inf 的副本

nav2 的局部/全局 costmap 改订 /scan_filtered，避免车体自回波和
贴墙回波在起点/窄道把车圈死；避障和 AMCL 继续用原始 /scan。

参数：
    min_range  默认 0.45 m（小于此值丢弃）
    max_range  默认 0.0（0 = 不限，>0 时大于此值的也丢弃）
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from scan_filter.core import filter_ranges


class ScanFilterNode(Node):
    def __init__(self):
        super().__init__('scan_filter')
        self.declare_parameter('min_range', 0.45)
        self.declare_parameter('max_range', 0.0)
        self.min_range = float(self.get_parameter('min_range').value)
        max_range = float(self.get_parameter('max_range').value)
        self.max_range = max_range if max_range > 0 else None
        self.publisher = self.create_publisher(
            LaserScan, 'scan_filtered', qos_profile_sensor_data)
        self.subscription = self.create_subscription(
            LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(
            'scan_filter: /scan -> /scan_filtered, drop < %.2f m%s'
            % (self.min_range,
               ', drop > %.2f m' % self.max_range if self.max_range else ''))

    def on_scan(self, message):
        out = LaserScan()
        out.header = message.header
        out.angle_min = message.angle_min
        out.angle_max = message.angle_max
        out.angle_increment = message.angle_increment
        out.time_increment = message.time_increment
        out.scan_time = message.scan_time
        out.range_min = message.range_min
        out.range_max = message.range_max
        out.ranges = filter_ranges(message.ranges, self.min_range,
                                   self.max_range)
        out.intensities = message.intensities
        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
