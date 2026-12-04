"""URL 二维码订单解析（qr_order_resolver/core.py）与车上物品服务的数据层测试。

全部不依赖 ROS / 网络：HTTP 通过 http_get 注入。
"""

import json

import pytest

from qr_order_resolver import core
from qr_order_resolver.item_server import ItemStore, _categories_from_json

URL = 'http://192.168.0.100:3000/api/food'


@pytest.fixture()
def config():
    return core.parse_config({
        'destination_map': {'food': 'food_point', 'daily': 'daily_point'},
        'item_destination_map': {'苹果': 'food_point_b'},
        'category_aliases': {'食品': 'food'},
        'default_destination': '',
        'failure_destinations': ['food_point', 'daily_point',
                                 'electronics_point'],
    })


# ----------------------------------------------------------------------
# URL 识别与提取
# ----------------------------------------------------------------------
def test_is_http_url_accepts_http_and_https():
    assert core.is_http_url(URL)
    assert core.is_http_url('https://example.com/api/food')
    assert core.is_http_url('  http://h:3000/api/food  ')


@pytest.mark.parametrize('text', [
    '', 'door_3', 'ftp://host/x', 'javascript:alert(1)', 'http://',
    'http:///api/food', 'http://host/a b', 'http host', None, 123,
])
def test_is_http_url_rejects(text):
    assert not core.is_http_url(text)


def test_is_http_url_respects_max_length():
    assert core.is_http_url('http://h/' + 'a' * 10, max_length=100)
    assert not core.is_http_url('http://h/' + 'a' * 200, max_length=100)


def test_extract_url_from_raw_wrapper():
    assert core.extract_url('{"raw": "%s"}' % URL) == URL


def test_extract_url_plain_and_json_string():
    assert core.extract_url(URL) == URL
    assert core.extract_url(json.dumps(URL)) == URL


def test_extract_url_ignores_legacy_json():
    assert core.extract_url('{"destination": "door_3"}') is None
    assert core.extract_url('{"order_id": "A03", "raw": "door_3"}') is None


def test_extract_url_ignores_garbage():
    assert core.extract_url('') is None
    assert core.extract_url(None) is None
    assert core.extract_url('hello http://not-a-url') is None


def test_category_from_url():
    assert core.category_from_url(URL) == 'food'
    assert core.category_from_url(URL + '/') == 'food'
    assert core.category_from_url(URL + '?x=1') == 'food'
    assert core.category_from_url(
        'http://h/api/F%6Fod') == 'food'
    assert core.category_from_url('http://h/api/') is None
    assert core.category_from_url('http://h/api/a/b') is None
    assert core.category_from_url('http://h/other/food') is None
    assert core.category_from_url('door_3') is None


# ----------------------------------------------------------------------
# 配置
# ----------------------------------------------------------------------
def test_parse_config_normalizes(config):
    assert config.destination_map['food'] == 'food_point'
    assert config.item_destination_map['苹果'] == 'food_point_b'
    assert config.category_aliases['食品'] == 'food'
    assert config.failure_destinations == (
        'food_point', 'daily_point', 'electronics_point')


def test_parse_config_defaults_and_strips():
    cfg = core.parse_config({'destination_map': {' food ': ' food_point '},
                             'failure_destinations': ' a '})
    assert cfg.destination_map == {'food': 'food_point'}
    assert cfg.failure_destinations == ('a',)


def test_parse_config_rejects_bad_types():
    with pytest.raises(ValueError):
        core.parse_config({'destination_map': ['food']})
    with pytest.raises(ValueError):
        core.parse_config({'failure_destinations': {'a': 1}})
    with pytest.raises(ValueError):
        core.parse_config('not a dict')


# ----------------------------------------------------------------------
# 网站响应
# ----------------------------------------------------------------------
def test_parse_website_response_ok_text():
    result = core.parse_website_response('{"code":200,"result":"苹果"}', 200)
    assert result.ok and result.item == '苹果' and result.attempts == 0


def test_parse_website_response_ok_bytes_with_bom():
    body = '﻿{"code": 200, "result": " 苹果 "}'.encode('utf-8')
    result = core.parse_website_response(body, 200)
    assert result.ok and result.item == '苹果'


def test_parse_website_response_code_string_and_float():
    assert core.parse_website_response('{"code":"200","result":"x"}').ok
    assert core.parse_website_response('{"code":200.0,"result":"x"}').ok


@pytest.mark.parametrize('body,status,error', [
    ('{"code":200,"result":"x"}', 500, 'http_status_500'),
    ('{"code":400,"result":"未知分类"}', 400, 'http_status_400'),
    ('{"code":0,"result":"x"}', 200, 'code_0'),
    ('{"code":200,"result":""}', 200, 'empty_result'),
    ('{"code":200,"result":null}', 200, 'empty_result'),
    ('{"code":200}', 200, 'empty_result'),
    ('not json', 200, 'invalid_json'),
    ('[1,2]', 200, 'json_not_object'),
    (None, 200, 'body_not_text'),
])
def test_parse_website_response_failures(body, status, error):
    result = core.parse_website_response(body, status)
    assert not result.ok
    assert result.error == error


# ----------------------------------------------------------------------
# 带重试的 HTTP
# ----------------------------------------------------------------------
def test_fetch_website_retries_until_ok():
    calls = []

    def http_get(url, timeout):
        calls.append(url)
        if len(calls) < 3:
            raise OSError('timeout')
        return 200, b'{"code":200,"result":"ok"}'

    result = core.fetch_website(URL, http_get, retry_count=2,
                                retry_backoff=0.0, sleep=lambda _s: None)
    assert result.ok and result.attempts == 3 and len(calls) == 3


def test_fetch_website_gives_up_after_retries():
    def http_get(url, timeout):
        return 500, b'boom'

    result = core.fetch_website(URL, http_get, retry_count=1,
                                retry_backoff=0.0, sleep=lambda _s: None)
    assert not result.ok
    assert result.attempts == 2
    assert result.error == 'http_status_500'


def test_fetch_website_wraps_exception():
    def http_get(url, timeout):
        raise RuntimeError('dns fail')

    result = core.fetch_website(URL, http_get)
    assert not result.ok and 'dns fail' in result.error


# ----------------------------------------------------------------------
# 目的地映射与订单
# ----------------------------------------------------------------------
def test_resolve_destination_priority(config):
    assert core.resolve_destination('苹果', 'food', config) == (
        'food_point_b', 'item_override')
    assert core.resolve_destination('大米', 'food', config) == (
        'food_point', 'category_map')
    assert core.resolve_destination('咖啡', 'drink', config) == ('', 'unmapped')
    cfg = core.parse_config({'default_destination': 'home'})
    assert core.resolve_destination('x', 'y', cfg) == ('home', 'default')


def test_build_order_success_and_aliases(config):
    order = core.build_order('QO-1', URL, config, item='苹果',
                             category_key='食品')
    data = order.to_dict()
    assert data['resolved'] is True
    assert data['reason'] == 'item_override'
    assert data['category'] == 'food'
    assert data['raw_category'] == '食品'
    assert data['destinations'] == ['food_point_b']
    assert data['destination'] == 'food_point_b'
    assert data['source'] == 'qr_url'


def test_build_order_fetch_failure_uses_all_points(config):
    order = core.build_order('QO-2', URL, config, category_key='food',
                             error='http_error: timeout')
    data = order.to_dict()
    assert data['resolved'] is False
    assert data['reason'] == 'fetch_failed'
    assert data['item'] == ''
    assert data['destinations'] == ['food_point', 'daily_point',
                                    'electronics_point']
    assert data['destination'] == 'food_point'


def test_build_order_unmapped_falls_back(config):
    cfg = core.parse_config({'failure_destinations': ['a', 'b']})
    data = core.build_order('QO-3', URL, cfg, item='x',
                            category_key='drink').to_dict()
    assert data['resolved'] is False and data['reason'] == 'unmapped'
    assert data['destinations'] == ['a', 'b']


def test_build_order_unmapped_without_fallback():
    order = core.build_order('QO-4', URL, core.parse_config({}),
                             item='x', category_key='drink')
    assert order.destinations == [] and order.destination == ''


# ----------------------------------------------------------------------
# host 白名单与去重
# ----------------------------------------------------------------------
def test_host_allowed_empty_means_any():
    assert core.host_allowed('http://1.2.3.4:3000/api/food', '')
    assert core.host_allowed('http://1.2.3.4:3000/api/food', None)


def test_host_allowed_wildcards():
    assert core.host_allowed(URL, '192.168.0.*')
    assert core.host_allowed(URL, '127.0.0.1,192.168.0.100')
    assert core.host_allowed(URL, '192.168.0.100:3000')
    assert not core.host_allowed(URL, '10.0.0.*')
    assert not core.host_allowed('http://example.com/x', ['192.168.*'])


def test_dedup_gate_cooldown():
    gate = core.DedupGate(cooldown=5.0)
    assert gate.accept(URL, now=10.0)
    assert not gate.accept(URL, now=12.0)
    assert gate.accept(URL, now=15.0)
    assert gate.accept('http://h/api/other', now=15.1)
    gate.reset()
    assert gate.accept(URL, now=15.2)


# ----------------------------------------------------------------------
# 车上物品服务的数据层
# ----------------------------------------------------------------------
def _write_items(tmp_path, data):
    path = tmp_path / 'items.json'
    path.write_text(json.dumps(data, ensure_ascii=False), encoding='utf-8')
    return str(path)


def test_categories_from_website_format():
    cats = _categories_from_json({'categories': {
        'food': {'name': '食品', 'items': ['苹果', ' 大米 ', '']},
        'daily': {'items': 'bad'},
    }})
    assert cats == {'food': ['苹果', '大米']}


def test_categories_from_flat_format():
    cats = _categories_from_json({'food': ['苹果'], 'daily': {'items': ['纸']}})
    assert cats == {'food': ['苹果'], 'daily': ['纸']}


def test_categories_from_json_rejects_empty():
    with pytest.raises(ValueError):
        _categories_from_json({})
    with pytest.raises(ValueError):
        _categories_from_json({'categories': {'food': {'items': []}}})


def test_item_store_pick_and_unknown(tmp_path):
    path = _write_items(tmp_path, {'categories': {
        'food': {'items': ['苹果']},
        'daily': {'items': ['牙刷']},
    }})
    store = ItemStore(path)
    assert store.pick('food') == '苹果'
    assert store.pick('nope') is None
    assert set(store.categories()) == {'food', 'daily'}


def test_item_store_reloads_on_change(tmp_path):
    path = _write_items(tmp_path, {'categories': {'food': {'items': ['苹果']}}})
    store = ItemStore(path)
    assert store.pick('food') == '苹果'
    import os
    import time
    time.sleep(0.02)
    _write_items(tmp_path, {'categories': {'food': {'items': ['香蕉']}}})
    os.utime(path, None)
    assert store.pick('food') == '香蕉'


def test_shipped_items_json_matches_site_categories():
    """车上数据应包含网站三个分类、各 100 项。"""
    import os
    path = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        'src', 'mission', 'qr_order_resolver', 'data', 'items.json')
    store = ItemStore(path)
    assert store.categories() == ['daily', 'electronics', 'food']
    for key in ('food', 'daily', 'electronics'):
        assert store.pick(key)
