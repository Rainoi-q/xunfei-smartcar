"""仿真里的「扫码 → 开去车间」导航节点（无 nav2 的替代品）。

mission_manager 在 NAVIGATING 阶段照常发布 /mission/nav_start 和
/control/nav_active；本节点就是仿真版 waypoint_nav：
    - 收到路线名（waypoints.yaml 的 waypoints 或 routes）后，
      用地图做 A* 规划 + 纯跟踪，直接把速度发到 /cmd_vel；
    - 导航阶段仲裁器（cmd_vel_arbiter）看到 nav_active=true 会让出
      /cmd_vel，不会和本节点抢方向盘；
    - 开到最后一段航点的 0.9 m 前对准点、原地转到航点朝向，
      发 /mission/nav_done=true，剩下最后一段直线交给泊车节点。

订阅：
    /mission/nav_start   std_msgs/String  路线名 == 航点名
    /mission/stop        std_msgs/Bool    取消导航
    /sim/pose            std_msgs/String  仿真车位姿 JSON

发布：
    /cmd_vel             geometry_msgs/Twist
    /mission/nav_done    std_msgs/Bool
    /mission/nav_status  std_msgs/String   JSON 规划/跟踪状态（调试用）

参数（sim.launch.py 传入）：
    waypoints_file   航点/路线 YAML（与实车 waypoint_nav 共用）
    map_yaml         导航用的栅格地图；必须和 virtual_sim 的同一张
    approach_back    泊车前对准点离航点的距离（米）
    min_clearance    路径离墙最小距离（米，车身半径 0.11）
"""

import json
import math
import os
import time
from collections import deque

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String

from virtual_sim.core import load_occupancy_map
from virtual_sim.nav_core import (
    build_clearance, choose_approach, in_bounds, lookahead_target,
    plan_path, world_to_cell, wrap_angle)

IDLE = 'IDLE'
WAIT = 'WAIT'      # 等待 nav_active 生效 / 首帧位姿
FOLLOW = 'FOLLOW'  # 纯跟踪
ALIGN = 'ALIGN'    # 到点后原地对准泊车朝向


def _clamp(value, low, high):
    return max(low, min(high, value))


class SimNav(Node):
    def __init__(self):
        super().__init__('sim_nav')

        default_wp = os.path.expanduser(
            '~/smartcar_ws/src/smartcar_bringup/config/waypoints.yaml')
        self.declare_parameter('waypoints_file', default_wp)
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('control_rate', 20.0)
        self.declare_parameter('lookahead', 0.40)
        self.declare_parameter('max_linear', 0.30)
        self.declare_parameter('max_angular', 1.0)
        self.declare_parameter('min_clearance', 0.16)
        self.declare_parameter('approach_back', 0.90)
        self.declare_parameter('goal_tol', 0.10)
        self.declare_parameter('yaw_tol', 0.08)
        self.declare_parameter('start_delay', 0.45)
        self.declare_parameter('nav_timeout', 150.0)
        self.declare_parameter('stall_window', 2.5)
        self.declare_parameter('stall_dist', 0.06)
        self.declare_parameter('status_rate', 1.0)

        self.lookahead = max(float(self.get_parameter('lookahead').value), 0.15)
        self.max_linear = max(float(self.get_parameter('max_linear').value), 0.05)
        self.max_angular = max(float(self.get_parameter('max_angular').value), 0.2)
        self.min_clearance = float(self.get_parameter('min_clearance').value)
        self.approach_back = max(float(self.get_parameter('approach_back').value), 0.0)
        self.goal_tol = max(float(self.get_parameter('goal_tol').value), 0.02)
        self.yaw_tol = max(float(self.get_parameter('yaw_tol').value), 0.02)
        self.start_delay = max(float(self.get_parameter('start_delay').value), 0.0)
        self.nav_timeout = max(float(self.get_parameter('nav_timeout').value), 10.0)
        self.stall_window = max(float(self.get_parameter('stall_window').value), 0.5)
        self.stall_dist = max(float(self.get_parameter('stall_dist').value), 0.01)
        self.status_period = 1.0 / max(
            float(self.get_parameter('status_rate').value), 0.2)

        waypoints_file = os.path.expanduser(
            str(self.get_parameter('waypoints_file').value))
        self.waypoints, self.routes = self._load_waypoints(waypoints_file)

        self.map_yaml = str(self.get_parameter('map_yaml').value or '')
        self.occupancy = None
        self.clearance = None
        if self.map_yaml:
            self.occupancy = load_occupancy_map(os.path.expanduser(self.map_yaml))
            self.clearance = build_clearance(self.occupancy.occupied,
                                             self.occupancy.resolution)
        else:
            self.get_logger().error(
                'map_yaml 为空：sim_nav 只能在真实栅格地图模式下导航')

        # 任务状态
        self.phase = IDLE
        self.route = ''
        self.targets = []          # [(x, y, yaw), ...]
        self.goal = None           # 最后一段的对准点
        self.goal_yaw = 0.0
        self.path = None
        self.start_time = 0.0
        self.plan_time = 0.0
        self.replan_count = 0
        self.history = deque(maxlen=120)  # (t, x, y)
        self._cmd_v = 0.0
        self._last_status = 0.0

        self.pose = None           # (x, y, yaw)
        self.pose_time = 0.0

        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_done = self.create_publisher(Bool, '/mission/nav_done', 10)
        self.pub_status = self.create_publisher(
            String, '/mission/nav_status', 10)

        self.create_subscription(
            String, '/mission/nav_start', self.on_nav_start, 10)
        self.create_subscription(Bool, '/mission/stop', self.on_stop, 10)
        self.create_subscription(String, '/sim/pose', self.on_pose, 10)

        rate = max(float(self.get_parameter('control_rate').value), 5.0)
        self.create_timer(1.0 / rate, self.tick)

        self.get_logger().info(
            '仿真导航启动：地图=%s 航点=%d 路线=%d v_max=%.2f 离墙=%.2fm' % (
                '有' if self.occupancy is not None else '无',
                len(self.waypoints), len(self.routes), self.max_linear,
                self.min_clearance))

    # ------------------------------------------------------------------
    def _load_waypoints(self, path):
        if not path or not os.path.exists(path):
            self.get_logger().warning('航点文件不存在：%s' % path)
            return {}, {}
        try:
            with open(path, 'r', encoding='utf-8') as handle:
                data = yaml.safe_load(handle) or {}
        except Exception as exc:
            self.get_logger().error('航点文件解析失败：%s' % exc)
            return {}, {}
        waypoints = {}
        for name, item in (data.get('waypoints') or {}).items():
            if not isinstance(item, dict):
                continue
            try:
                waypoints[str(name)] = (
                    float(item.get('x', 0.0)),
                    float(item.get('y', 0.0)),
                    float(item.get('yaw', 0.0)))
            except (TypeError, ValueError):
                continue
        routes = {str(k): v for k, v in (data.get('routes') or {}).items()}
        return waypoints, routes

    def on_pose(self, msg):
        try:
            data = json.loads(msg.data)
            self.pose = (float(data['x']), float(data['y']),
                         float(data['yaw']))
            self.pose_time = time.monotonic()
        except (ValueError, TypeError, KeyError):
            return

    # ------------------------------------------------------------------
    def _resolve_targets(self, route):
        """路线名 → 航点列表。支持 routes 多段和单个 waypoint。"""
        if route in self.routes:
            names = self.routes[route]
            if not isinstance(names, (list, tuple)) or not names:
                return None
            targets = []
            for name in names:
                item = self.waypoints.get(str(name))
                if item is None:
                    return None
                targets.append(item)
            return targets
        item = self.waypoints.get(route)
        if item is not None:
            return [item]
        return None

    def on_nav_start(self, msg):
        route = (msg.data or '').strip()
        if not route:
            return
        if self.phase != IDLE:
            self.get_logger().info('导航中，忽略新的 nav_start：%s' % route)
            return
        if self.occupancy is None:
            self.get_logger().error('没有地图，无法导航到 %s' % route)
            self._finish(False, 'no_map')
            return
        targets = self._resolve_targets(route)
        if not targets:
            self.get_logger().error(
                '未知路线/航点：%s（waypoints.yaml 里没有）' % route)
            self._finish(False, 'unknown_route')
            return

        self.route = route
        self.targets = targets
        self.goal = None
        self.path = None
        self.replan_count = 0
        self.history.clear()
        self.start_time = time.monotonic()
        # 先等 nav_active 传到仲裁器，再发速度，避免和巡线抢一拍
        self.plan_time = self.start_time + self.start_delay
        self.phase = WAIT
        self.get_logger().info(
            '导航开始：%s（%d 个航点，终点 %s）' % (
                route, len(targets),
                ' -> '.join('(%.2f,%.2f)' % (t[0], t[1]) for t in targets)))

    def on_stop(self, msg):
        if not bool(msg.data):
            return
        if self.phase == IDLE:
            return
        self.phase = IDLE
        self.path = None
        self._publish(0.0, 0.0)
        self.get_logger().info('收到停车指令，取消导航')

    # ------------------------------------------------------------------
    def tick(self):
        if self.phase == IDLE:
            return
        now = time.monotonic()
        if now - self.start_time > self.nav_timeout:
            self._finish(False, 'timeout')
            return
        if self.pose is None:
            return  # 等 /sim/pose 首帧
        x, y, yaw = self.pose

        if self.phase == WAIT:
            if now < self.plan_time:
                self._publish(0.0, 0.0)
                return
            if not self._plan(x, y):
                return
            self.phase = FOLLOW

        if self.phase == FOLLOW:
            self._follow(x, y, yaw, now)
        elif self.phase == ALIGN:
            self._align(yaw)

        if now - self._last_status >= self.status_period:
            self._last_status = now
            self._publish_status(x, y)

    def _plan(self, x, y):
        """从当前位置规划到最后一个航点的对准点（中间航点依次路过）。"""
        goal_xy = choose_approach(
            self.occupancy, self.clearance, self.targets[-1],
            self.approach_back, self.min_clearance)
        seg_goals = [(t[0], t[1]) for t in self.targets[:-1]] + [goal_xy]
        path = []
        prev = (x, y)
        for goal in seg_goals:
            if math.hypot(goal[0] - prev[0], goal[1] - prev[1]) < 0.12:
                path.append(goal)
                prev = goal
                continue
            segment = plan_path(self.occupancy, prev, goal,
                                self.min_clearance,
                                clearance=self.clearance)
            if segment is None:
                self._finish(False, 'no_path')
                return False
            path.extend(segment[1:] if path else segment)
            prev = goal
        if not path:
            path = [goal_xy]
        self.path = path
        self.goal = goal_xy
        self.goal_yaw = self.targets[-1][2]
        self.history.clear()
        self.get_logger().info(
            '规划完成：%d 个路径点，对准点 (%.2f, %.2f) 朝向 %.2f' % (
                len(path), goal_xy[0], goal_xy[1], self.goal_yaw))
        return True

    # ------------------------------------------------------------------
    def _follow(self, x, y, yaw, now):
        gx, gy = self.goal
        d_goal = math.hypot(gx - x, gy - y)
        if d_goal <= self.goal_tol:
            self.phase = ALIGN
            self._publish(0.0, 0.0)
            return

        target = lookahead_target(self.path, x, y, self.lookahead)
        if target is None:
            self._finish(False, 'empty_path')
            return
        alpha = wrap_angle(math.atan2(target[1] - y, target[0] - x) - yaw)

        if abs(alpha) > 0.9:
            # 大偏差先原地转正，避免低速画大弧线擦到门框
            self._publish(0.0, _clamp(1.5 * alpha, -0.9, 0.9))
            self._cmd_v = 0.0
            return

        scale = self._clearance_scale(x, y)
        v = self.max_linear * scale * max(
            0.35, 1.0 - 0.7 * abs(alpha) / 1.2)
        v = min(v, max(0.06, 0.7 * d_goal))
        w = 2.0 * v * math.sin(alpha) / self.lookahead
        w = _clamp(w, -self.max_angular, self.max_angular)
        self._publish(v, w)
        self._check_stall(x, y, now)

    def _clearance_scale(self, x, y):
        """离墙越近开得越慢：0.16m 处 35%，0.30m 以上全速。"""
        row, col = world_to_cell(self.occupancy, x, y)
        if not in_bounds(self.clearance.shape, row, col):
            return 0.35
        margin = float(self.clearance[row, col])
        span = max(0.30 - self.min_clearance, 1e-3)
        return _clamp((margin - self.min_clearance) / span, 0.35, 1.0)

    def _check_stall(self, x, y, now):
        """命令在前进但车身 2.5s 内几乎没动 → 撞墙被仿真拦下，重规划一次。"""
        if self._cmd_v <= 0.05:
            return
        self.history.append((now, x, y))
        while self.history and now - self.history[0][0] > self.stall_window:
            self.history.popleft()
        if len(self.history) < 4:
            return
        oldest = self.history[0]
        # 历史必须真的跨满一个窗口才判定。起步/刚转完向的前几个控制周期
        # 位移本来就只有几厘米，按 0.2s 的历史判会误报“卡死”。
        if now - oldest[0] < self.stall_window * 0.8:
            return
        if math.hypot(x - oldest[1], y - oldest[2]) >= self.stall_dist:
            return

        if self.replan_count >= 1:
            self._finish(False, 'stalled')
            return
        self.replan_count += 1
        self.get_logger().warning('2.5s 内几乎没前进，尝试重新规划')
        self.history.clear()
        if not self._plan(x, y):
            return
        if self.phase != IDLE:
            self.phase = FOLLOW

    def _align(self, yaw):
        err = wrap_angle(self.goal_yaw - yaw)
        if abs(err) <= self.yaw_tol:
            self._publish(0.0, 0.0)
            self._finish(True, 'arrived')
            return
        self._publish(0.0, _clamp(1.5 * err, -0.8, 0.8))

    # ------------------------------------------------------------------
    def _publish(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.pub_cmd.publish(msg)
        self._cmd_v = float(linear)

    def _publish_status(self, x, y):
        remain = -1.0
        if self.goal is not None:
            remain = round(math.hypot(self.goal[0] - x, self.goal[1] - y), 2)
        payload = {
            'phase': self.phase,
            'route': self.route,
            'targets': [list(t[:2]) for t in self.targets],
            'goal': list(self.goal) if self.goal else None,
            'remain': remain,
            'replans': self.replan_count,
            'elapsed': round(time.monotonic() - self.start_time, 1),
        }
        self.pub_status.publish(
            String(data=json.dumps(payload, ensure_ascii=False)))

    def _finish(self, ok, reason):
        self._publish(0.0, 0.0)
        self.pub_done.publish(Bool(data=bool(ok)))
        self.phase = IDLE
        self.path = None
        if ok:
            self.get_logger().info('导航完成：到达泊车对准点')
        else:
            self.get_logger().error('导航失败：%s' % reason)

    def destroy_node(self):
        try:
            self._publish(0.0, 0.0)
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SimNav()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
