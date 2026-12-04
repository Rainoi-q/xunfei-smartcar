#!/usr/bin/env python3
"""手动发布 URL 二维码内容，不上实物码也能联调整条链路。

等价于摄像头看到一张内容为 URL 的二维码后 vision_detect 的消息：
    {"raw": "http://192.168.0.100:3000/api/food"}

用法（车上，先 source 工作区）：
    python3 tools/publish_qr_url.py --url http://192.168.0.100:3000/api/food
    python3 tools/publish_qr_url.py --url http://192.168.0.100:3000/api/daily \
        --repeat 3
    # 也可用 ros2 topic pub：
    ros2 topic pub --once /perception/qr_payload std_msgs/msg/String \
        "{data: '{\"raw\":\"http://192.168.0.100:3000/api/food\"}'}"
"""

import argparse
import json
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class UrlPublisher(Node):
    def __init__(self, url, topic, repeat, period):
        super().__init__('publish_qr_url')
        self._msg = String(data=json.dumps({'raw': url}, ensure_ascii=False))
        self._pub = self.create_publisher(String, topic, 10)
        self._repeat = max(int(repeat), 1)
        self._sent = 0
        self._period = max(float(period), 0.1)
        self._timer = self.create_timer(self._period, self._tick)
        self.get_logger().info(
            '发布 %s -> %s（%d 次）' % (topic, url, self._repeat))

    def _tick(self):
        self._pub.publish(self._msg)
        self._sent += 1
        if self._sent >= self._repeat:
            self.destroy_timer(self._timer)
            self.get_logger().info('已发布 %d 次' % self._sent)
            rclpy.shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description='发布 URL 二维码内容')
    parser.add_argument('--url', required=True,
                        help='二维码内容，如 http://192.168.0.100:3000/api/food')
    parser.add_argument('--topic', default='/perception/qr_payload')
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--period', type=float, default=1.0,
                        help='重复发布间隔（秒）')
    args, ros_args = parser.parse_known_args(argv)

    if not args.url.lower().startswith(('http://', 'https://')):
        sys.exit('--url 必须是 http(s) URL：%s' % args.url)

    rclpy.init(args=ros_args)
    node = UrlPublisher(args.url, args.topic, args.repeat, args.period)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
