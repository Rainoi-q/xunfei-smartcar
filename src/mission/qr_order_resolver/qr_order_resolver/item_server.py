#!/usr/bin/env python3
"""车上自带的物品查询 HTTP 服务（纯标准库，无需 Node.js）。

协议与电脑端 Node 网站完全一致：
    GET /api/<category>  -> {"code": 200, "result": "<随机物品>"}   (200)
    未知分类             -> {"code": 400, "result": "未知分类或分类无物品"} (400)
    GET /health          -> {"code": 200, "result": "ok", "categories": [...]}

数据文件默认使用本包安装的 share/qr_order_resolver/data/items.json
（源文件拷贝自 D:\\讯飞杯2026\\二维码网站\\二维码网站\\data.json，
格式 {"categories": {"food": {"name": "食品", "items": [...]}, ...}}）。

用法：
    ros2 run qr_order_resolver qr_item_server --port 3000
    python3 -m qr_order_resolver.item_server --port 3000 --data-file items.json
"""

import argparse
import json
import os
import random
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote, urlparse

API_PREFIX = '/api/'
NOT_FOUND_BODY = {'code': 400, 'result': '未知分类或分类无物品'}


# ----------------------------------------------------------------------
# 数据
# ----------------------------------------------------------------------
def default_data_file():
    """按安装位置/源码树/当前目录的顺序找 items.json。"""
    candidates = []
    try:
        from ament_index_python.packages import get_package_share_directory
        candidates.append(os.path.join(
            get_package_share_directory('qr_order_resolver'),
            'data', 'items.json'))
    except Exception:
        pass
    # 源码树：.../qr_order_resolver/qr_order_resolver/item_server.py
    package_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    candidates.append(os.path.join(package_root, 'data', 'items.json'))
    candidates.append(os.path.join(os.getcwd(), 'data', 'items.json'))
    for path in candidates:
        if os.path.isfile(path):
            return path
    return candidates[0]


def _categories_from_json(data):
    """兼容网站 data.json 与简化格式，返回 {key: [items]}。"""
    categories = data.get('categories') if isinstance(data, dict) else None
    if categories is None and isinstance(data, dict):
        categories = data
    if not isinstance(categories, dict) or not categories:
        raise ValueError('数据文件缺少 categories')
    result = {}
    for key, value in categories.items():
        items = value.get('items') if isinstance(value, dict) else value
        if not isinstance(items, list):
            continue
        clean = [str(item).strip() for item in items if str(item).strip()]
        if clean:
            result[str(key)] = clean
    if not result:
        raise ValueError('数据文件里没有任何分类的物品')
    return result


class ItemStore:
    """线程安全地读取物品表；数据文件变化后自动重载。"""

    def __init__(self, path):
        self.path = os.path.abspath(path)
        self._lock = threading.Lock()
        self._mtime = None
        self._categories = {}
        self.reload(force=True)

    def reload(self, force=False):
        stat = os.stat(self.path)
        mtime = stat.st_mtime
        with self._lock:
            if not force and self._mtime == mtime:
                return
            with open(self.path, 'r', encoding='utf-8-sig') as handle:
                data = json.load(handle)
            self._categories = _categories_from_json(data)
            self._mtime = mtime

    def _refresh(self):
        try:
            self.reload()
        except (OSError, ValueError):
            pass  # 重载失败时继续用上一份数据

    def pick(self, key):
        self._refresh()
        with self._lock:
            items = self._categories.get(key)
            if not items:
                return None
            return random.choice(items)

    def categories(self):
        self._refresh()
        with self._lock:
            return sorted(self._categories.keys())


# ----------------------------------------------------------------------
# HTTP
# ----------------------------------------------------------------------
class RequestHandler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    store = None  # 由 create_server 注入

    def _send_json(self, status, payload):
        body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        if self.command != 'HEAD':
            self.wfile.write(body)

    def do_GET(self):
        path = urlparse(self.path).path
        if path == '/health':
            self._send_json(200, {
                'code': 200, 'result': 'ok',
                'categories': self.store.categories(),
            })
            return
        if path.startswith(API_PREFIX):
            key = unquote(path[len(API_PREFIX):]).strip().lower()
            if not key or '/' in key:
                self._send_json(400, dict(NOT_FOUND_BODY))
                return
            item = self.store.pick(key)
            if item is None:
                self._send_json(400, dict(NOT_FOUND_BODY))
                return
            self._send_json(200, {'code': 200, 'result': item})
            return
        self._send_json(404, {'code': 404, 'result': 'not found'})

    do_HEAD = do_GET

    def log_message(self, fmt, *args):
        sys.stderr.write('[qr_item_server] %s %s\n' % (
            self.address_string(), fmt % args))


def create_server(host='0.0.0.0', port=3000, data_file=None):
    store = ItemStore(data_file or default_data_file())
    handler = type('BoundRequestHandler', (RequestHandler,), {'store': store})
    httpd = ThreadingHTTPServer((host, int(port)), handler)
    httpd.daemon_threads = True
    return httpd, store


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='车上物品查询服务（与电脑端 Node 网站同协议）')
    parser.add_argument('--host', default='0.0.0.0')
    parser.add_argument('--port', type=int, default=3000)
    parser.add_argument('--data-file', default=None,
                        help='items.json 路径（默认使用包内安装的数据）')
    args = parser.parse_args(argv)

    data_file = args.data_file or default_data_file()
    try:
        httpd, store = create_server(args.host, args.port, data_file)
    except (OSError, ValueError) as exc:
        sys.stderr.write('启动失败: %s (data-file=%s)\n' % (exc, data_file))
        return 2

    sys.stderr.write(
        '[qr_item_server] 监听 http://%s:%d  数据: %s  分类: %s\n' % (
            args.host, args.port, data_file,
            ', '.join(store.categories())))
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        sys.stderr.write('\n[qr_item_server] 退出\n')
    finally:
        httpd.server_close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
