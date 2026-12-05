#!/usr/bin/env python3
"""URL 二维码订单解析节点。

订阅 /perception/qr_payload：
    {"raw": "http://192.168.0.100:3000/api/food"}   (普通文本码的 vision_detect 包装)
访问 URL 得到网站返回的物品 → 按 qr_order.yaml 映射到加工点 →
发布 /mission/order 让 mission_manager 执行“导航 + 泊车”。

线程模型：HTTP 只在单个后台 worker 线程里做，结果通过 queue 交给
10 Hz 定时器，由定时器统一发布/打印日志（worker 不碰 rclpy）。
"""

import json
import queue
import threading
import time
import urllib.error
import urllib.request

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from qr_order_resolver import core

try:
    import requests
except ImportError:  # 车上已装 python3-requests，这里只是兜底
    requests = None

try:
    import yaml
except ImportError:
    yaml = None

READY_STATES = core.READY_STATES
# 比赛流程里车先开到 1 号点再扫码：这两个状态必须接受二维码下单
ACCEPT_STATES = READY_STATES + ('NAV_POINT1', 'WAIT_QR')


# ----------------------------------------------------------------------
# HTTP（不让代理劫持局域网请求；不跟随重定向）
# ----------------------------------------------------------------------
def make_http_get():
    """返回 http_get(url, timeout) -> (status, body)。"""
    if requests is not None:
        def http_get_requests(url, timeout):
            session = requests.Session()
            session.trust_env = False
            response = session.get(url, timeout=timeout,
                                   allow_redirects=False)
            return response.status_code, response.content
        return http_get_requests

    class _NoRedirect(urllib.request.HTTPRedirectHandler):
        def redirect_request(self, req, fp, code, msg, headers, newurl):
            return None  # 不跟随，由 urllib 抛 HTTPError

    opener = urllib.request.build_opener(
        urllib.request.ProxyHandler({}), _NoRedirect())

    def http_get_urllib(url, timeout):
        try:
            with opener.open(url, timeout=timeout) as response:
                return response.getcode(), response.read()
        except urllib.error.HTTPError as exc:
            return exc.code, exc.read()

    return http_get_urllib


# ----------------------------------------------------------------------
# 后台查询线程
# ----------------------------------------------------------------------
class QueryWorker:
    """串行执行网站查询，结果回传给定时器线程。"""

    def __init__(self, http_get, config, timeout, retry_count, retry_backoff):
        self._http_get = http_get
        self._config = config
        self._timeout = timeout
        self._retry_count = retry_count
        self._retry_backoff = retry_backoff
        self._requests = queue.Queue(maxsize=1)
        self.results = queue.Queue()
        self._thread = threading.Thread(target=self._run, daemon=True,
                                        name='qr_order_http')
        self._thread.start()

    def submit(self, job):
        try:
            self._requests.put_nowait(job)
            return True
        except queue.Full:
            return False

    def stop(self):
        try:
            while True:
                self._requests.get_nowait()
        except queue.Empty:
            pass
        try:
            self._requests.put_nowait(None)
        except queue.Full:
            pass

    def _run(self):
        while True:
            job = self._requests.get()
            if job is None:
                return
            started = time.monotonic()
            try:
                result = core.fetch_website(
                    job['url'], self._http_get,
                    timeout=self._timeout,
                    retry_count=self._retry_count,
                    retry_backoff=self._retry_backoff)
            except Exception as exc:  # 防御：任何异常都不能弄死线程
                result = core.WebsiteResult(
                    ok=False, error='worker_error: %s' % exc)
            latency_ms = (time.monotonic() - started) * 1000.0

            if result.ok:
                order = core.build_order(
                    job['order_id'], job['url'], self._config,
                    item=result.item, category_key=job['category'])
            else:
                order = core.build_order(
                    job['order_id'], job['url'], self._config,
                    category_key=job['category'], error=result.error)

            self.results.put({
                'job': job,
                'result': result,
                'order': order,
                'latency_ms': latency_ms,
            })


# ----------------------------------------------------------------------
# 节点
# ----------------------------------------------------------------------
def load_yaml_file(path):
    if not path:
        return {}
    if yaml is None:
        raise RuntimeError('缺少 python3-yaml，无法读取 %s' % path)
    with open(path, 'r', encoding='utf-8') as handle:
        return yaml.safe_load(handle) or {}


class OrderNode(Node):
    def __init__(self):
        super().__init__('qr_order_resolver')

        self.declare_parameter('qr_topic', '/perception/qr_payload')
        self.declare_parameter('order_topic', '/mission/order')
        self.declare_parameter('status_topic', '/perception/qr_order_status')
        self.declare_parameter('mission_status_topic', '/mission/status')
        self.declare_parameter('config_file', '')
        self.declare_parameter('query_timeout', 3.0)
        self.declare_parameter('retry_count', 1)
        self.declare_parameter('retry_backoff', 0.5)
        self.declare_parameter('cooldown', 5.0)
        self.declare_parameter('allowed_hosts', '')
        self.declare_parameter('max_url_length', core.DEFAULT_MAX_URL_LENGTH)

        self._max_url_length = max(
            int(self.get_parameter('max_url_length').value), 16)
        self._allowed_hosts = core.split_host_patterns(
            self.get_parameter('allowed_hosts').value)
        self._dedup = core.DedupGate(
            self.get_parameter('cooldown').value)
        self._mission_state = None
        self._seq = 0
        self._events = queue.Queue()

        config_file = str(self.get_parameter('config_file').value or '')
        try:
            self._config = core.parse_config(load_yaml_file(config_file))
            if not config_file:
                self.get_logger().warn(
                    '未指定 config_file，目的地映射为空（只能靠 default_destination）')
            else:
                self.get_logger().info('订单配置: %s' % config_file)
        except Exception as exc:
            self._config = core.OrderConfig()
            self.get_logger().error('读取订单配置失败，使用空映射: %s' % exc)

        self._worker = QueryWorker(
            make_http_get(), self._config,
            timeout=float(self.get_parameter('query_timeout').value),
            retry_count=int(self.get_parameter('retry_count').value),
            retry_backoff=float(self.get_parameter('retry_backoff').value))

        qr_topic = str(self.get_parameter('qr_topic').value)
        mission_status_topic = str(
            self.get_parameter('mission_status_topic').value)
        self._order_pub = self.create_publisher(
            String, str(self.get_parameter('order_topic').value), 10)
        self._status_pub = self.create_publisher(
            String, str(self.get_parameter('status_topic').value), 10)

        self.create_subscription(
            String, qr_topic, self._on_qr, 10)
        self.create_subscription(
            String, mission_status_topic, self._on_mission_status, 10)
        self.create_timer(0.1, self._flush)
        self.get_logger().info(
            'qr_order_resolver 就绪：%s -> %s' % (
                qr_topic, str(self.get_parameter('order_topic').value)))

    # ---------------- 回调（单线程 executor） ----------------
    def _on_mission_status(self, msg):
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(data, dict):
            self._mission_state = data.get('state')

    def _on_qr(self, msg):
        url = core.extract_url(msg.data, self._max_url_length)
        if url is None:
            return  # 旧 JSON 码由 mission_manager 的 on_qr 处理

        if self._mission_state not in ACCEPT_STATES \
                and self._mission_state is not None:
            self._events.put({
                'state': 'busy', 'url': url,
                'mission_state': self._mission_state,
                'error': 'mission_busy',
            })
            return
        if not core.host_allowed(url, self._allowed_hosts):
            self._events.put({
                'state': 'rejected_host', 'url': url,
                'error': 'host_not_allowed',
            })
            return
        if not self._dedup.accept(url, time.monotonic()):
            return

        category = core.category_from_url(url) or ''
        self._seq += 1
        order_id = 'QO-%d-%03d' % (int(time.time() * 1000), self._seq % 1000)
        job = {
            'order_id': order_id,
            'url': url,
            'category': category,
            'submitted_at': time.time(),
        }
        if not self._worker.submit(job):
            self._dedup.reset()
            self._events.put({
                'state': 'busy', 'url': url,
                'error': 'query_in_flight',
            })
            return
        self._events.put({
            'state': 'querying', 'url': url,
            'order_id': order_id, 'category': category,
        })

    # ---------------- 定时器：统一发布 ----------------
    def _flush(self):
        while True:
            try:
                event = self._events.get_nowait()
            except queue.Empty:
                break
            self._publish_status(event)

        while True:
            try:
                outcome = self._worker.results.get_nowait()
            except queue.Empty:
                break
            self._on_query_done(outcome)

    def _on_query_done(self, outcome):
        job = outcome['job']
        result = outcome['result']
        order = outcome['order']
        latency_ms = int(outcome['latency_ms'])

        status = {
            'state': 'resolved' if result.ok else 'fetch_failed',
            'order_id': job['order_id'],
            'url': job['url'],
            'category': job['category'],
            'item': result.item,
            'code': result.code,
            'attempts': result.attempts,
            'latency_ms': latency_ms,
            'error': result.error,
            'destinations': list(order.destinations),
            'resolved': bool(order.resolved),
        }
        if order.destinations:
            self._order_pub.publish(String(data=json.dumps(
                order.to_dict(), ensure_ascii=False)))
            status['state'] = 'dispatched'
        else:
            status['state'] = 'no_destination'
            status['error'] = status['error'] or 'no_destination'
        self._publish_status(status)

        if result.ok:
            self.get_logger().info(
                '订单 %s: %s/%s -> %s (%d ms)' % (
                    job['order_id'], order.category, order.item,
                    ','.join(order.destinations) or '<无>', latency_ms))
        else:
            self.get_logger().warn(
                '订单 %s 查询失败(%s)，%s' % (
                    job['order_id'], result.error,
                    ('依次前往 ' + ','.join(order.destinations))
                    if order.destinations else '无兜底加工点'))

    def _publish_status(self, status):
        payload = dict(status)
        payload.setdefault('timestamp', time.time())
        payload.setdefault('mission_state', self._mission_state)
        self._status_pub.publish(String(data=json.dumps(
            payload, ensure_ascii=False)))

    def destroy_node(self):
        self._worker.stop()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = OrderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
