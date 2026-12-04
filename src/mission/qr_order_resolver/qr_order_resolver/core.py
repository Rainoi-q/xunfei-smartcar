"""URL 二维码订单解析（不依赖 ROS）。

二维码内容是网站 URL：
    http://<host>:3000/api/<category>
访问后网站返回：
    {"code": 200, "result": "<随机物品>"}

本模块只做纯逻辑：URL 识别/提取、类别解析、响应解析、
目的地映射与“查询失败依次去三个加工点”的清单生成，
便于在本机用 pytest 单测（HTTP 通过参数注入，不在 core 里发请求）。
"""

import fnmatch
import json
import time
from dataclasses import dataclass, field
from typing import Optional, Tuple
from urllib.parse import unquote, urlparse

DEFAULT_MAX_URL_LENGTH = 2048
API_PREFIX = '/api/'
READY_STATES = ('IDLE', 'DONE', 'FAILED')


@dataclass(frozen=True)
class OrderConfig:
    """qr_order.yaml 的解析结果。"""

    destination_map: dict = field(default_factory=dict)       # 类别 -> 加工点路线
    item_destination_map: dict = field(default_factory=dict)  # 物品 -> 加工点路线（优先）
    category_aliases: dict = field(default_factory=dict)      # 别名 -> 类别 key
    default_destination: str = ''                             # 类别未映射时的兜底
    failure_destinations: tuple = ()                          # 查询失败时依次访问


@dataclass
class WebsiteResult:
    """一次网站查询的结果。"""

    ok: bool
    item: str = ''
    code: object = None
    error: str = ''
    status: int = 0
    attempts: int = 0


@dataclass
class Order:
    """发给 /mission/order 的订单。"""

    order_id: str
    item: str
    category: str
    raw_category: str
    destination: str
    destinations: list
    source_url: str
    resolved: bool
    reason: str
    error: str = ''

    def to_dict(self):
        return {
            'order_id': self.order_id,
            'source': 'qr_url',
            'item': self.item,
            'category': self.category,
            'raw_category': self.raw_category,
            'destination': self.destination,
            'destinations': list(self.destinations),
            'source_url': self.source_url,
            'resolved': bool(self.resolved),
            'reason': self.reason,
            'error': self.error,
        }


def _as_str_map(value, name):
    if value is None:
        return {}
    if not isinstance(value, dict):
        raise ValueError('%s 必须是字典' % name)
    result = {}
    for key, val in value.items():
        key = str(key).strip()
        val = str(val).strip()
        if key and val:
            result[key] = val
    return result


def parse_config(data):
    """把 qr_order.yaml 的 dict 规范化为 OrderConfig。"""
    if data is None:
        data = {}
    if not isinstance(data, dict):
        raise ValueError('qr_order 配置必须是字典')

    failure = data.get('failure_destinations') or []
    if isinstance(failure, str):
        failure = [failure]
    if not isinstance(failure, (list, tuple)):
        raise ValueError('failure_destinations 必须是列表')

    return OrderConfig(
        destination_map=_as_str_map(data.get('destination_map'),
                                    'destination_map'),
        item_destination_map=_as_str_map(data.get('item_destination_map'),
                                         'item_destination_map'),
        category_aliases=_as_str_map(data.get('category_aliases'),
                                     'category_aliases'),
        default_destination=str(data.get('default_destination') or '').strip(),
        failure_destinations=tuple(
            str(item).strip() for item in failure if str(item).strip()),
    )


# ----------------------------------------------------------------------
# URL 与二维码内容
# ----------------------------------------------------------------------
def is_http_url(text, max_length=DEFAULT_MAX_URL_LENGTH):
    """仅接受 http/https、host 非空、无空白、限长的 URL。"""
    if not isinstance(text, str):
        return False
    text = text.strip()
    if not text or len(text) > int(max_length):
        return False
    if any(ch.isspace() for ch in text):
        return False
    try:
        parsed = urlparse(text)
    except ValueError:
        return False
    if parsed.scheme.lower() not in ('http', 'https'):
        return False
    return bool(parsed.netloc and parsed.hostname)


def extract_url(payload_text, max_length=DEFAULT_MAX_URL_LENGTH):
    """从 /perception/qr_payload 的字符串里取出 URL。

    兼容三种来源：
      - {"raw": "http://..."}     普通文本码经 vision_detect 包装后的形式
      - "http://..."              纯文本
      - "\\"http://...\\""         JSON 字符串
    旧 JSON 码（{"destination": "door_3"}）返回 None，继续走原流程。
    """
    if not isinstance(payload_text, str):
        return None
    text = payload_text.strip()
    if not text:
        return None

    candidates = []
    try:
        data = json.loads(text)
    except (ValueError, TypeError):
        data = None

    if isinstance(data, dict):
        raw = data.get('raw')
        if isinstance(raw, str):
            candidates.append(raw)
    elif isinstance(data, str):
        candidates.append(data)
    else:
        candidates.append(text)

    for candidate in candidates:
        candidate = candidate.strip()
        if is_http_url(candidate, max_length):
            return candidate
    return None


def category_from_url(url):
    """从 /api/<key> 路径取类别 key；不符合格式返回 None。"""
    if not is_http_url(url):
        return None
    try:
        path = urlparse(url).path
    except ValueError:
        return None
    path = path.rstrip('/')
    if not path.startswith(API_PREFIX):
        return None
    key = path[len(API_PREFIX):]
    if not key or '/' in key:
        return None
    key = unquote(key).strip().lower()
    return key or None


# ----------------------------------------------------------------------
# 网站响应与 HTTP
# ----------------------------------------------------------------------
def parse_website_response(body, status_code=200):
    """解析 {"code":200,"result":"物品"}；2xx 且 code==200、result 非空才算成功。"""
    try:
        status = int(status_code)
    except (TypeError, ValueError):
        status = 0
    result = WebsiteResult(ok=False, status=status)
    if not (200 <= status < 300):
        result.error = 'http_status_%d' % status
        return result

    if isinstance(body, bytes):
        try:
            text = body.decode('utf-8-sig')
        except UnicodeDecodeError:
            text = body.decode('utf-8', errors='replace')
    elif isinstance(body, str):
        text = body
    else:
        result.error = 'body_not_text'
        return result

    try:
        data = json.loads(text)
    except (ValueError, TypeError):
        result.error = 'invalid_json'
        return result

    if not isinstance(data, dict):
        result.error = 'json_not_object'
        return result

    result.code = data.get('code')
    try:
        code_ok = int(result.code) == 200
    except (TypeError, ValueError):
        code_ok = False
    if not code_ok:
        result.error = 'code_%s' % result.code
        return result

    item = data.get('result')
    if not isinstance(item, str) or not item.strip():
        result.error = 'empty_result'
        return result

    result.ok = True
    result.item = item.strip()
    return result


def fetch_website(url, http_get, timeout=3.0, retry_count=0,
                  retry_backoff=0.5, sleep=time.sleep):
    """带重试的查询。http_get(url, timeout) -> (status, body)。"""
    attempts = 0
    total = max(int(retry_count), 0) + 1
    last = WebsiteResult(ok=False)
    for index in range(total):
        attempts += 1
        try:
            status, body = http_get(url, timeout)
            last = parse_website_response(body, status)
        except Exception as exc:  # 网络/超时/解析异常都走重试
            last = WebsiteResult(ok=False, error='http_error: %s' % exc)
        if last.ok:
            last.attempts = attempts
            return last
        if index + 1 < total:
            try:
                sleep(retry_backoff)
            except Exception:
                pass
    last.attempts = attempts
    return last


# ----------------------------------------------------------------------
# 目的地映射与订单
# ----------------------------------------------------------------------
def resolve_destination(item, category, config):
    """返回 (目的地, 命中原因)，优先级：物品覆盖 > 类别 > 兜底。"""
    item = (item or '').strip()
    category = (category or '').strip().lower()
    if item and item in config.item_destination_map:
        return config.item_destination_map[item], 'item_override'
    if category and category in config.destination_map:
        return config.destination_map[category], 'category_map'
    if config.default_destination:
        return config.default_destination, 'default'
    return '', 'unmapped'


def build_order(order_id, source_url, config, item='', category_key='',
                error=''):
    """生成订单；成功用类别映射，失败/未映射用 failure_destinations 依次去。"""
    raw_category = (category_key or '').strip().lower()
    category = config.category_aliases.get(raw_category, raw_category)

    if error:
        failure = list(config.failure_destinations)
        return Order(
            order_id=order_id,
            item='',
            category=category,
            raw_category=raw_category,
            destination=failure[0] if failure else '',
            destinations=failure,
            source_url=source_url,
            resolved=False,
            reason='fetch_failed',
            error=error,
        )

    destination, reason = resolve_destination(item, category, config)
    if not destination:
        failure = list(config.failure_destinations)
        return Order(
            order_id=order_id,
            item=item,
            category=category,
            raw_category=raw_category,
            destination=failure[0] if failure else '',
            destinations=failure,
            source_url=source_url,
            resolved=False,
            reason='unmapped',
            error='unmapped_category',
        )

    return Order(
        order_id=order_id,
        item=item,
        category=category,
        raw_category=raw_category,
        destination=destination,
        destinations=[destination],
        source_url=source_url,
        resolved=True,
        reason=reason,
    )


# ----------------------------------------------------------------------
# host 白名单与去重
# ----------------------------------------------------------------------
def split_host_patterns(value):
    """允许 CSV 字符串或列表；空值返回空列表。"""
    if value is None:
        return []
    if isinstance(value, str):
        items = value.split(',')
    else:
        try:
            items = list(value)
        except TypeError:
            return []
    return [str(item).strip().lower() for item in items
            if str(item).strip()]


def host_allowed(url, allowed_hosts):
    """空模式=不限制；否则按 host 或 host:port 做通配匹配。"""
    patterns = split_host_patterns(allowed_hosts)
    if not patterns:
        return True
    try:
        parsed = urlparse(url)
    except ValueError:
        return False
    hostname = (parsed.hostname or '').lower()
    netloc = (parsed.netloc or '').lower()
    for pattern in patterns:
        if fnmatch.fnmatchcase(hostname, pattern) or \
                fnmatch.fnmatchcase(netloc, pattern):
            return True
    return False


class DedupGate:
    """同一个 URL 在冷却时间内只查询一次。"""

    def __init__(self, cooldown=5.0):
        self.cooldown = max(float(cooldown), 0.0)
        self._last_key = None
        self._last_time = None

    def accept(self, key, now):
        key = str(key)
        if (self._last_key == key and self._last_time is not None
                and now - self._last_time < self.cooldown):
            return False
        self._last_key = key
        self._last_time = now
        return True

    def reset(self):
        self._last_key = None
        self._last_time = None
