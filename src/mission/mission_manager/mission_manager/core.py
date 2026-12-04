"""任务状态机（不依赖 ROS）。

IDLE --start--> NAVIGATING --nav_done--> DOCKING --parked--> DONE
                     |                      |
                     +------ 失败/超时 ------+--> FAILED
任意状态 --reset--> IDLE

单段任务 = 一个目的地（来自二维码或手动话题）；
URL 二维码查询失败时，qr_order_resolver 下发多段加工点（LegQueue），
mission_manager 逐段执行：每段导航 → 泊车，段间自动推进。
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
