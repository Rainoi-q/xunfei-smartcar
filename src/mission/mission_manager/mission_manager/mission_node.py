"""任务状态机：二维码下单 → nav2 导航 → 泊车投递 / 比赛全流程。

两种流程：
  旧流程（扫码后出发）：/mission/start 发路线名 → 导航 → 二维码泊车。
  比赛流程：/mission/start 发 "run" →
      起点 → NAV_POINT1（1 号点）→ WAIT_QR（等墙上的码）→
      对应加工区 → HOLD_DOCK 停 5s → NAV_POINT5（5 号点）→
      HOLD_POINT5 停 5s → LINE_RUN（蓝底双白线居中巡线）。

订阅：
    /perception/qr_payload   std_msgs/String   二维码 JSON（旧流程自动下单）
                                              URL 码交给 qr_order_resolver
    /mission/order           std_msgs/String   qr_order_resolver 的订单 JSON
                                              destinations 可含多段加工点
    /mission/start           std_msgs/String   手动开始：路线名 / JSON /
                                              "run"（比赛流程）
    /mission/reset           std_msgs/Bool     true 回到 IDLE
    /mission/nav_done        std_msgs/Bool     航点导航结果
    /mission/parked          std_msgs/Bool     泊车结果（旧流程）

发布：
    /mission/nav_start       std_msgs/String   发给 waypoint_nav 的路线名
    /mission/stop            std_msgs/Bool     取消导航
    /control/parking_enable  std_msgs/Bool     启动/停止泊车（旧流程）
    /control/line_enable     std_msgs/Bool     暂停/恢复巡线（比赛流程最后一段）
    /control/nav_active      std_msgs/Bool     导航阶段让 nav2 独占 /cmd_vel
    /mission/state           std_msgs/String   一行状态，HUD/视频用
    /mission/status          std_msgs/String   JSON 详细状态
    /mission/event           std_msgs/String   状态迁移事件（含订单信息）

对应功能：④⑨⑬ 的串联；① ② ③ 语音/多指令/语义按本次范围不实现。
"""

import json
import os
import time

import rclpy
import yaml
from rclpy.node import Node
from std_msgs.msg import Bool, String

from mission_manager.core import (
    DOCKING, IDLE, READY_STATES, CompetitionRun, LegQueue,
    MissionMachine, parse_qr_destination)


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')

        default_alias = os.path.expanduser(
            '~/smartcar_ws/src/smartcar_bringup/config/destinations.yaml')
        self.declare_parameter('auto_start_from_qr', True)
        # qr_order_resolver 的订单（URL 码查网站 → 加工点，可多段）
        self.declare_parameter('auto_start_from_order', True)
        self.declare_parameter('destinations_file', default_alias)
        self.declare_parameter('mission_timeout', 240.0)
        self.declare_parameter('status_rate', 1.0)
        # 仿真/局部演示没有 nav2 时置 true：二维码下单后直接进入泊车
        self.declare_parameter('skip_navigation', False)
        # 启动时是否直接使能巡线。比赛流程是 nav2 先走，巡线必须最后才开，
        # 默认 false；单独跑巡线（car_run.sh line）时由脚本显式打开。
        self.declare_parameter('initial_line_enable', False)

        # ---- 比赛流程（/mission/start 发 "run"）----
        self.declare_parameter('run_start_point', 'dock_1')   # 1 号点
        self.declare_parameter('run_final_point', 'dock_5')   # 5 号点
        self.declare_parameter('run_dock_hold_sec', 5.0)      # 加工区停靠
        self.declare_parameter('run_final_hold_sec', 5.0)     # 5 号点等待
        self.declare_parameter('run_wait_qr_timeout', 90.0)   # 1 号点等码
        self.declare_parameter('run_timeout', 360.0)          # 扫码→5 号点

        self.auto_start = bool(
            self.get_parameter('auto_start_from_qr').value)
        self.auto_start_from_order = bool(
            self.get_parameter('auto_start_from_order').value)
        self.skip_navigation = bool(
            self.get_parameter('skip_navigation').value)
        self.alias_file = os.path.expanduser(
            str(self.get_parameter('destinations_file').value))
        self.machine = MissionMachine(
            timeout=float(self.get_parameter('mission_timeout').value))
        self.machine.state_since = time.monotonic()
        self.aliases = self._load_aliases()
        self._legs = LegQueue()

        self.initial_line_enable = bool(
            self.get_parameter('initial_line_enable').value)
        self.run = CompetitionRun(
            start_point=str(self.get_parameter('run_start_point').value),
            final_point=str(self.get_parameter('run_final_point').value),
            dock_hold_sec=float(
                self.get_parameter('run_dock_hold_sec').value),
            final_hold_sec=float(
                self.get_parameter('run_final_hold_sec').value),
            wait_qr_timeout=float(
                self.get_parameter('run_wait_qr_timeout').value),
            timeout=float(self.get_parameter('run_timeout').value))
        # 'run'=比赛流程；'mission'=旧流程；None=空闲
        self._mode = None

        self._last_state = None
        self._last_status = 0.0
        self._last_park_enable = 0.0
        self._initial_published = False

        self.pub_nav_start = self.create_publisher(
            String, '/mission/nav_start', 10)
        self.pub_stop = self.create_publisher(Bool, '/mission/stop', 10)
        self.pub_parking = self.create_publisher(
            Bool, '/control/parking_enable', 10)
        self.pub_line = self.create_publisher(
            Bool, '/control/line_enable', 10)
        self.pub_nav_active = self.create_publisher(
            Bool, '/control/nav_active', 10)
        self.pub_state = self.create_publisher(String, '/mission/state', 10)
        self.pub_status = self.create_publisher(String, '/mission/status', 10)
        self.pub_event = self.create_publisher(String, '/mission/event', 10)

        self.create_subscription(
            String, '/perception/qr_payload', self.on_qr, 10)
        self.create_subscription(
            String, '/mission/order', self.on_order, 10)
        self.create_subscription(String, '/mission/start', self.on_start, 10)
        self.create_subscription(Bool, '/mission/reset', self.on_reset, 10)
        self.create_subscription(
            Bool, '/mission/nav_done', self.on_nav_done, 10)
        self.create_subscription(
            Bool, '/mission/parked', self.on_parked, 10)

        rate = max(float(self.get_parameter('status_rate').value), 0.2)
        self.create_timer(1.0 / rate, self.tick)

        self.get_logger().info(
            '任务管理器启动：二维码自动下单=%s 订单自动下单=%s '
            '超时=%.0fs 目的地别名=%d 条' % (
                self.auto_start, self.auto_start_from_order,
                self.machine.timeout, len(self.aliases)))
        self.get_logger().info(
            '比赛流程：%s → 扫码 → 加工区停 %.0fs → %s 等 %.0fs → 巡线 '
            '（发 /mission/start "run" 开始）' % (
                self.run.start_point, self.run.dock_hold_sec,
                self.run.final_point, self.run.final_hold_sec))

    # ------------------------------------------------------------------
    def _load_aliases(self):
        if not os.path.exists(self.alias_file):
            return {}
        try:
            with open(self.alias_file, 'r', encoding='utf-8') as handle:
                data = yaml.safe_load(handle) or {}
            aliases = data.get('aliases') or {}
            return {str(k): str(v) for k, v in aliases.items()}
        except Exception as exc:
            self.get_logger().warning('目的地别名文件解析失败：%s' % exc)
            return {}

    def _resolve_route(self, destination):
        return self.aliases.get(destination, destination)

    def _publish_gates(self, line=None, nav=None):
        """line/nav 传 None 表示本次不改。"""
        if line is not None:
            self.pub_line.publish(Bool(data=bool(line)))
        if nav is not None:
            self.pub_nav_active.publish(Bool(data=bool(nav)))

    # ------------------------------------------------------------------
    def on_qr(self, msg):
        if not self.auto_start:
            return

        raw = (msg.data or '').strip()
        if not raw:
            return

        if self._mode == 'run':
            # 比赛流程里二维码由 /mission/order 承担，不再旧流程自动下单；
            # 流程失败后也留在 run 模式等 reset，不让旧流程偷偷接管。
            if self.run.active():
                self.get_logger().info(
                    '比赛流程进行中，忽略二维码直接下单：%s' % raw)
            else:
                self.get_logger().info(
                    '比赛流程已结束（%s），忽略二维码；先 /mission/reset'
                    % self.run.state)
            return

        destination, data, url_ignored = parse_qr_destination(raw)
        if url_ignored:
            # 内容是网站 URL：由 qr_order_resolver 查物品、映射加工点后
            # 通过 /mission/order 再来启动任务
            self.get_logger().info(
                'URL 二维码交由 qr_order_resolver 处理：%s' % raw)
            return

        if self.machine.state != IDLE:
            self.get_logger().info('已有任务在执行，忽略新二维码')
            return
        if not destination:
            self.get_logger().warning('二维码没有目的地字段：%s' % raw)
            return

        self._legs.reset()
        self._begin(destination, data, source='qr')

    def on_order(self, msg):
        """qr_order_resolver 的订单：destinations 可含多个加工点（依次访问）。"""
        if not self.auto_start_from_order:
            return
        try:
            order = json.loads(msg.data or '')
        except (ValueError, TypeError):
            self.get_logger().warning('订单不是合法 JSON：%s' % msg.data)
            return
        if not isinstance(order, dict):
            self.get_logger().warning('订单格式不是对象：%s' % msg.data)
            return

        legs = order.get('destinations')
        if not isinstance(legs, list) or not legs:
            legs = [order.get('destination')]
        legs = [str(item).strip() for item in legs if str(item).strip()]
        if not legs:
            self.get_logger().error('订单没有可用目的地，忽略')
            return

        if self._mode == 'run':
            if not self.run.active():
                # 失败/结束后停在 run 模式，等 reset；不要回退到旧流程
                self.get_logger().info(
                    '比赛流程已结束（%s），忽略订单；先 /mission/reset'
                    % self.run.state)
                return
            self.get_logger().info(
                '比赛流程收到订单 %s：物品=%s 类别=%s 加工点=%s' % (
                    order.get('order_id', '-'), order.get('item') or '-',
                    order.get('category') or '-', ' -> '.join(legs)))
            action = self.run.order(legs, time.monotonic())
            if action is not None:
                self._apply_run_action(action)
                self._emit_event('run_order', destinations=legs)
            return

        if self.machine.state not in READY_STATES:
            self.get_logger().info(
                '当前状态 %s，忽略订单 %s' % (
                    self.machine.state, order.get('order_id', '')))
            return

        self._legs.reset(legs)
        self.get_logger().info(
            '收到订单 %s：物品=%s 类别=%s 加工点=%s' % (
                order.get('order_id', '-'), order.get('item') or '-',
                order.get('category') or '-', ' -> '.join(legs)))
        self._begin(self._legs.current(), order, source='url_order')

    def on_start(self, msg):
        text = (msg.data or '').strip()
        if not text:
            return

        if text.lower() in ('run', 'competition', 'run_start'):
            if self._mode == 'run' and self.run.active():
                self.get_logger().warning('比赛流程已在执行，忽略重复开始')
                return
            if (self._mode == 'mission'
                    and self.machine.state not in READY_STATES):
                self.get_logger().warning(
                    '旧任务状态 %s 未结束，先发 /mission/reset'
                    % self.machine.state)
                return
            action = self.run.start(time.monotonic())
            if action is None:
                return
            self._mode = 'run'
            self.pub_stop.publish(Bool(data=False))
            self._apply_run_action(action)
            self._emit_event('run_start')
            self.get_logger().info(
                '比赛流程开始：%s → 等二维码 → 加工区停 %.0fs → %s 等 %.0fs '
                '→ 巡线' % (
                    self.run.start_point, self.run.dock_hold_sec,
                    self.run.final_point, self.run.final_hold_sec))
            return

        if self.machine.state != IDLE:
            self.get_logger().warning(
                '当前状态 %s，先发 /mission/reset 再开始' % self.machine.state)
            return

        order = {}
        destination = text
        if text.startswith('{'):
            try:
                data = json.loads(text)
                if isinstance(data, dict):
                    order = data
                    destination = str(
                        data.get('destination') or data.get('route') or '')
            except (ValueError, TypeError):
                destination = text
        if not destination:
            self.get_logger().warning('手动任务缺少目的地')
            return
        self._mode = 'mission'
        self._legs.reset()
        self._begin(destination, order, source='manual')

    def _begin(self, destination, order, source):
        route = self._resolve_route(destination)
        now = time.monotonic()
        if not self.machine.start(destination, route, order, now):
            return
        self._publish_gates(line=False, nav=not self.skip_navigation)
        self.pub_nav_start.publish(String(data=route))
        self._emit_state(force=True)
        self._emit_event('start', source=source)
        self.get_logger().info(
            '任务开始：%s -> 路线 %s（来源 %s）' % (
                destination, route, source))

        if self.skip_navigation:
            # 仿真/无 nav2 场景：跳过导航，直接开始泊车
            self.machine.nav_done(True, now)
            self.pub_parking.publish(Bool(data=True))
            self._emit_state(force=True)
            self._emit_event('nav_skipped')
            self.get_logger().info('skip_navigation=true，直接进入泊车')
        else:
            self.pub_parking.publish(Bool(data=False))

    # ------------------------------------------------------------------
    def on_nav_done(self, msg):
        now = time.monotonic()
        ok = bool(msg.data)

        if self._mode == 'run' and self.run.active():
            action = self.run.nav_done(ok, now)
            if action is not None:
                self._apply_run_action(action)
                self._emit_event('nav_done', ok=ok,
                                 leg=self.run.legs.position(),
                                 legs=len(self.run.legs))
            return

        if not self.machine.nav_done(ok, now):
            return
        self._publish_gates(nav=False)
        if ok:
            self.pub_parking.publish(Bool(data=True))
            self.get_logger().info('导航完成，开始泊车投递')
        else:
            self.pub_parking.publish(Bool(data=False))
            self._legs.reset()
            self.get_logger().error('导航失败')
        self._emit_state(force=True)
        self._emit_event('nav_done', ok=ok, leg=self._legs.position(),
                         legs=len(self._legs))

    def on_parked(self, msg):
        if self._mode == 'run':
            # 比赛流程的"泊车"是到点停车 hold 秒，不用二维码泊车节点
            return
        now = time.monotonic()
        ok = bool(msg.data)
        if not self.machine.parked(ok, now):
            return
        self.pub_parking.publish(Bool(data=False))
        self._publish_gates(nav=False)
        self._emit_state(force=True)
        self._emit_event('parked', ok=ok, leg=self._legs.position(),
                         legs=len(self._legs))
        if not ok:
            self._legs.reset()
            self.get_logger().error('泊车失败，任务终止')
            return

        if self._legs.advance():
            order = dict(self.machine.current.order)
            next_leg = self._legs.current()
            self.get_logger().info(
                '第 %d/%d 段完成，继续前往下一加工点 %s' % (
                    self._legs.position() - 1, len(self._legs), next_leg))
            self._begin(next_leg, order, source='url_order_next')
            return

        if len(self._legs) > 1:
            self.get_logger().info(
                '任务完成：已到达投递点（共 %d 段全部完成）' % len(self._legs))
        else:
            self.get_logger().info('任务完成：已到达投递点')
        # 保留队列用于 /mission/status 显示 leg/legs；
        # 下次下单/手动开始/复位时再清空

    def on_reset(self, msg):
        if not msg.data:
            return
        self.pub_stop.publish(Bool(data=True))
        self.pub_parking.publish(Bool(data=False))
        # 复位=停车：巡线不自动恢复，防止车在投递点自己又动起来；
        # 要重新巡线请显式发 /control/line_enable true
        self._publish_gates(line=False, nav=False)
        self._legs.reset()
        self.run.reset(time.monotonic())
        self._mode = None
        self.machine.reset(time.monotonic())
        self._emit_state(force=True)
        self._emit_event('reset')
        self.get_logger().info('任务状态已复位')

    def tick(self):
        now = time.monotonic()
        if not self._initial_published:
            # 启动时把开关状态广播一次，晚启动的节点也能收到。
            # 巡线默认不开：比赛流程先 nav2 导航，巡线要等 5 号点之后。
            self._initial_published = True
            self._publish_gates(
                line=self.initial_line_enable, nav=False)

        if self._mode == 'run' and self.run.active():
            action = self.run.tick(now)
            if action is not None:
                self._apply_run_action(action)
                self._emit_event('run_tick', step=action.kind,
                                 route=action.route)

        if self.machine.tick(now):
            self.pub_stop.publish(Bool(data=True))
            self.pub_parking.publish(Bool(data=False))
            self._publish_gates(line=False, nav=False)
            self._legs.reset()
            self._emit_state(force=True)
            self._emit_event('timeout')
            self.get_logger().error('任务超时，已请求停车')

        if (self.machine.state == DOCKING
                and now - self.machine.state_since <= 3.0
                and now - self._last_park_enable >= 0.5):
            # 启动竞态兜底：parking 订阅可能还没和本节点配对成功，
            # 首次 parking_enable=true 会丢。泊车节点对重复 true 幂等，
            # 进入 DOCKING 的前 3 秒每 0.5 秒补发一次；
            # 3 秒后必须停，否则泊车 DONE 的那个 tick 会把它重新拉起来。
            self._last_park_enable = now
            self.pub_parking.publish(Bool(data=True))

        self._emit_state(force=False)
        if now - self._last_status >= 1.0:
            self._last_status = now
            self._publish_status()

    # ------------------------------------------------------------------
    # 比赛流程动作执行
    # ------------------------------------------------------------------
    def _apply_run_action(self, action):
        if action is None:
            return
        if action.kind == 'nav':
            self._publish_gates(line=False, nav=True)
            self.pub_parking.publish(Bool(data=False))
            self.pub_nav_start.publish(String(data=action.route))
            self.get_logger().info('比赛流程：导航到 %s' % action.route)
        elif action.kind == 'stop':
            self._publish_gates(line=False, nav=False)
            self.pub_parking.publish(Bool(data=False))
            self.get_logger().info(
                '比赛流程：原地停车（%s）' % self.run.state)
        elif action.kind == 'line':
            self.pub_parking.publish(Bool(data=False))
            self._publish_gates(line=True, nav=False)
            self.get_logger().info('比赛流程：开始巡线')
        elif action.kind == 'fail':
            self.pub_stop.publish(Bool(data=True))
            self._publish_gates(line=False, nav=False)
            self.pub_parking.publish(Bool(data=False))
            self.get_logger().error(
                '比赛流程失败：%s' % self.run.message)
        self._emit_state(force=True)

    def _active_state(self):
        if self._mode == 'run':
            return self.run.state
        return self.machine.state

    def _status_fields(self):
        if self._mode == 'run':
            label = self.run.label()
            return {
                'state': self.run.state,
                'destination': label,
                'route': label,
                'message': self.run.message,
                'order': {},
            }
        mission = self.machine.current
        return {
            'state': self.machine.state,
            'destination': mission.destination,
            'route': mission.route,
            'message': mission.message,
            'order': mission.order,
        }

    def _emit_state(self, force=False):
        state = self._active_state()
        if not force and state == self._last_state:
            return
        self._last_state = state
        text = state
        if self._mode == 'run':
            label = self.run.label()
            if label:
                text += ' ' + label
        elif self.machine.current.route:
            text += ' ' + self.machine.current.route
        self.pub_state.publish(String(data=text))

    def _publish_status(self):
        payload = dict(self._status_fields())
        if self._mode == 'run':
            legs = self.run.legs
            started_at = self.run.started_at
        else:
            legs = self._legs
            started_at = self.machine.current.started_at
        payload.update({
            'mode': self._mode or 'idle',
            'leg': legs.position(),
            'legs': len(legs),
            'leg_destination': legs.current(),
            'elapsed': round(time.monotonic() - started_at, 1)
            if started_at else 0.0,
        })
        self.pub_status.publish(
            String(data=json.dumps(payload, ensure_ascii=False)))

    def _emit_event(self, kind, **extra):
        payload = {'event': kind}
        payload.update(self._status_fields())
        payload.update(extra)
        self.pub_event.publish(
            String(data=json.dumps(payload, ensure_ascii=False)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MissionManager()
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
