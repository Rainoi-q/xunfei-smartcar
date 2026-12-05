"""任务状态机（不依赖 ROS）。

旧流程（扫码后出发）：
IDLE --start--> NAVIGATING --nav_done--> DOCKING --parked--> DONE
                     |                      |
                     +------ 失败/超时 ------+--> FAILED
任意状态 --reset--> IDLE

单段任务 = 一个目的地（来自二维码或手动话题）；
URL 二维码查询失败时，qr_order_resolver 下发多段加工点（LegQueue），
mission_manager 逐段执行：每段导航 → 泊车，段间自动推进。

比赛流程（先开到 1 号点再扫码）：
IDLE --start--> NAV_POINT1 --到达--> WAIT_QR --订单--> NAV_PROCESSING
  --到达--> HOLD_DOCK(5s) --下一段或--> NAV_POINT5 --到达--> HOLD_POINT5(5s)
  --到点--> LINE_RUN（蓝底双白线居中巡线）
失败/超时 → FAILED；任意状态 --reset--> IDLE。
"""

import json
from dataclasses import dataclass, field
from urllib.parse import urlparse

IDLE = 'IDLE'
NAVIGATING = 'NAVIGATING'
DOCKING = 'DOCKING'
DONE = 'DONE'
FAILED = 'FAILED'
READY_STATES = (IDLE, DONE, FAILED)


@dataclass
class Mission:
    destination: str = ''
    route: str = ''
    order: dict = field(default_factory=dict)
    started_at: float = 0.0
    message: str = ''


class MissionMachine:
    def __init__(self, timeout=180.0):
        self.timeout = max(10.0, float(timeout))
        self.state = IDLE
        self.current = Mission()
        self.state_since = 0.0

    def start(self, destination, route, order, now):
        if self.state in (NAVIGATING, DOCKING):
            return False
        self.current = Mission(destination=str(destination),
                               route=str(route),
                               order=dict(order or {}),
                               started_at=float(now),
                               message='started')
        self.state = NAVIGATING
        self.state_since = float(now)
        return True

    def nav_done(self, ok, now):
        if self.state != NAVIGATING:
            return False
        if ok:
            self.state = DOCKING
            self.current.message = 'arrived at dock area'
        else:
            self.state = FAILED
            self.current.message = 'navigation failed'
        self.state_since = float(now)
        return True

    def parked(self, ok, now):
        if self.state != DOCKING:
            return False
        self.state = DONE if ok else FAILED
        self.current.message = 'delivered' if ok else 'docking failed'
        self.state_since = float(now)
        return True

    def tick(self, now):
        """超时检查，返回是否发生超时。"""
        if self.state not in (NAVIGATING, DOCKING):
            return False
        if now - self.current.started_at > self.timeout:
            self.state = FAILED
            self.current.message = 'mission timeout'
            self.state_since = float(now)
            return True
        return False

    def reset(self, now):
        self.state = IDLE
        self.current = Mission()
        self.state_since = float(now)


# ----------------------------------------------------------------------
# URL 二维码守卫与多段加工点
# ----------------------------------------------------------------------
def is_url_like(text):
    """二维码内容是否是 http(s) URL（由 qr_order_resolver 负责下单）。"""
    if not isinstance(text, str):
        return False
    text = text.strip()
    if not text or any(ch.isspace() for ch in text):
        return False
    try:
        parsed = urlparse(text)
    except ValueError:
        return False
    return parsed.scheme.lower() in ('http', 'https') and bool(
        parsed.netloc and parsed.hostname)


def parse_qr_destination(raw):
    """解析 /perception/qr_payload 的文本。

    返回 (destination, order, url_ignored)：
      - 旧 JSON 码：{"destination": "door_3"} -> ("door_3", {...}, False)
      - 纯文本码："door_3"                  -> ("door_3", {"raw": ...}, False)
      - URL 码（网站 URL）：                  -> ("", {...}, True)
        URL 交给 qr_order_resolver 查网站，mission_manager 不直接当目的地。
    """
    raw = (raw or '').strip()
    if not raw:
        return '', {}, False

    try:
        data = json.loads(raw)
        if not isinstance(data, dict):
            data = {'raw': raw}
    except (ValueError, TypeError):
        data = {'raw': raw}

    destination = str(data.get('destination') or data.get('raw') or '').strip()
    if destination and is_url_like(destination):
        return '', data, True
    return destination, data, False


class LegQueue:
    """多段加工点队列：查询失败时依次访问多个加工点。"""

    def __init__(self, legs=None):
        self._legs = []
        self._index = 0
        self.reset(legs)

    def reset(self, legs=None):
        if legs is not None:
            self._legs = [str(item).strip() for item in legs
                          if item is not None and str(item).strip()]
            self._index = 0
        else:
            self._legs = []
            self._index = 0

    def __len__(self):
        return len(self._legs)

    def current(self):
        if 0 <= self._index < len(self._legs):
            return self._legs[self._index]
        return ''

    def advance(self):
        """前进一段；还有下一段返回 True，最后一段之后返回 False。"""
        if self._index < len(self._legs):
            self._index += 1
        return self._index < len(self._legs)

    def remaining(self):
        return max(len(self._legs) - self._index, 0)

    def position(self):
        """当前是第几段（1 起）；队列为空返回 0。"""
        if not self._legs:
            return 0
        return min(self._index + 1, len(self._legs))


# ----------------------------------------------------------------------
# 比赛流程：起点 → 1 号点扫码 → 对应加工区停 5s → 5 号点等 5s → 巡线
# ----------------------------------------------------------------------
RUN_NAV_POINT1 = 'NAV_POINT1'
RUN_WAIT_QR = 'WAIT_QR'
RUN_NAV_PROCESSING = 'NAV_PROCESSING'
RUN_HOLD_DOCK = 'HOLD_DOCK'
RUN_NAV_POINT5 = 'NAV_POINT5'
RUN_HOLD_POINT5 = 'HOLD_POINT5'
RUN_LINE = 'LINE_RUN'

NAV = 'nav'      # 开始导航到 action.route
STOP = 'stop'    # 原地停车（关掉 nav/巡线两个命令源）
LINE = 'line'    # 开始巡线
FAIL = 'fail'    # 流程失败，请求停车


@dataclass
class RunAction:
    """状态机要求节点执行的动作（纯逻辑，便于单测）。"""

    kind: str = ''
    route: str = ''


class CompetitionRun:
    """比赛流程状态机（纯逻辑）。

    扫码时机与旧流程相反：先开到 1 号点，再在原地等二维码订单。
    订单可以提前到：去 1 号点的路上读到码先存起来，到点后直接去加工区。
    加工区停靠是"到点停车 hold 秒"，不走二维码引导泊车（加工区没有
    对准用的码）。
    """

    def __init__(self, start_point='dock_1', final_point='dock_5',
                 dock_hold_sec=5.0, final_hold_sec=5.0,
                 wait_qr_timeout=90.0, timeout=360.0):
        self.start_point = str(start_point)
        self.final_point = str(final_point)
        self.dock_hold_sec = max(0.0, float(dock_hold_sec))
        self.final_hold_sec = max(0.0, float(final_hold_sec))
        self.wait_qr_timeout = max(1.0, float(wait_qr_timeout))
        self.timeout = max(10.0, float(timeout))

        self.state = IDLE
        self.legs = LegQueue()
        self.message = ''
        self.started_at = 0.0
        self.wait_since = 0.0
        self.hold_until = 0.0

    # ------------------------------------------------------------------
    def active(self):
        """导航/停靠/里判断流程是否还在推进（巡线阶段也算）。"""
        return self.state not in READY_STATES

    def start(self, now):
        if self.state not in READY_STATES:
            return None
        self.legs.reset()
        self.state = RUN_NAV_POINT1
        self.started_at = float(now)
        self.wait_since = 0.0
        self.hold_until = 0.0
        self.message = 'heading to point 1'
        return RunAction(NAV, self.start_point)

    def order(self, destinations, now):
        """收到二维码订单。去 1 号点路上先存，到点等待时才立即出发。"""
        legs = [str(item).strip() for item in (destinations or [])
                if str(item).strip()]
        if not legs:
            return None
        if self.state == RUN_WAIT_QR:
            self.legs.reset(legs)
            self.state = RUN_NAV_PROCESSING
            self.message = 'order accepted at point 1'
            return RunAction(NAV, self.legs.current())
        if self.state == RUN_NAV_POINT1:
            self.legs.reset(legs)
            self.message = 'order stored on the way to point 1'
            return None
        return None

    def nav_done(self, ok, now):
        if self.state == RUN_NAV_POINT1:
            if not ok:
                return self._fail('navigation to point 1 failed')
            if len(self.legs):
                self.state = RUN_NAV_PROCESSING
                self.message = 'heading to processing area'
                return RunAction(NAV, self.legs.current())
            self.state = RUN_WAIT_QR
            self.wait_since = float(now)
            self.message = 'waiting for qr at point 1'
            return RunAction(STOP)

        if self.state == RUN_NAV_PROCESSING:
            if not ok:
                return self._fail('navigation to processing area failed')
            self.state = RUN_HOLD_DOCK
            self.hold_until = float(now) + self.dock_hold_sec
            self.message = 'parked at processing area'
            return RunAction(STOP)

        if self.state == RUN_NAV_POINT5:
            if not ok:
                return self._fail('navigation to point 5 failed')
            self.state = RUN_HOLD_POINT5
            self.hold_until = float(now) + self.final_hold_sec
            self.message = 'waiting at point 5'
            return RunAction(STOP)
        return None

    def tick(self, now):
        now = float(now)
        if self.state in (RUN_NAV_POINT1, RUN_WAIT_QR, RUN_NAV_PROCESSING,
                          RUN_HOLD_DOCK, RUN_NAV_POINT5, RUN_HOLD_POINT5):
            if now - self.started_at > self.timeout:
                return self._fail('run timeout')

        if self.state == RUN_WAIT_QR:
            if now - self.wait_since > self.wait_qr_timeout:
                return self._fail('no qr detected at point 1')
            return None

        if self.state == RUN_HOLD_DOCK and now >= self.hold_until:
            if self.legs.advance():
                self.state = RUN_NAV_PROCESSING
                self.message = 'heading to next processing area'
                return RunAction(NAV, self.legs.current())
            self.state = RUN_NAV_POINT5
            self.message = 'heading to point 5'
            return RunAction(NAV, self.final_point)

        if self.state == RUN_HOLD_POINT5 and now >= self.hold_until:
            self.state = RUN_LINE
            self.message = 'line following'
            return RunAction(LINE)
        return None

    def reset(self, now):
        self.state = IDLE
        self.legs.reset()
        self.message = ''
        self.started_at = 0.0
        self.wait_since = 0.0
        self.hold_until = 0.0

    # ------------------------------------------------------------------
    def label(self):
        """给 /mission/state、HUD 用的一行位置说明。"""
        if self.state == RUN_NAV_POINT1:
            return self.start_point
        if self.state == RUN_WAIT_QR:
            return self.start_point
        if self.state in (RUN_NAV_PROCESSING, RUN_HOLD_DOCK):
            return self.legs.current()
        if self.state in (RUN_NAV_POINT5, RUN_HOLD_POINT5):
            return self.final_point
        if self.state == RUN_LINE:
            return 'line'
        return ''

    def _fail(self, message):
        self.state = FAILED
        self.message = message
        return RunAction(FAIL)
