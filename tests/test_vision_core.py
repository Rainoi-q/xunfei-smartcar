"""巡线跟踪器与二维码解析的测试。"""

import math

import numpy as np
import pytest

from vision_detect.core import (DEFAULT_REQUIRED_FIELDS, DualLineTracker,
                                LineTracker, parse_qr_payload)


def _tracker(**kwargs):
    params = dict(num_bands=10, band_height_px=12, min_pixels=200,
                  max_slope=1.5)
    params.update(kwargs)
    return LineTracker(**params)


def test_straight_line_at_center():
    mask = np.zeros((480, 640), dtype=np.uint8)
    mask[:, 300:320] = 255
    result = _tracker().extract(mask)
    assert not result.lost
    assert abs(result.offset) < 0.05
    assert result.bands_used >= 5


def test_line_on_right_gives_positive_offset():
    mask = np.zeros((480, 640), dtype=np.uint8)
    mask[:, 490:520] = 255
    result = _tracker().extract(mask)
    assert not result.lost
    assert result.offset > 0.4


def test_line_on_left_gives_negative_offset():
    mask = np.zeros((480, 640), dtype=np.uint8)
    mask[:, 110:140] = 255
    result = _tracker().extract(mask)
    assert not result.lost
    assert result.offset < -0.4


def test_diagonal_line_reports_slope():
    height, width = 480, 640
    mask = np.zeros((height, width), dtype=np.uint8)
    for y in range(height):
        # 越往上（y 变小）线越靠右
        center = int(200 + (height - y) * 0.4)
        mask[y, max(0, center - 6):min(width, center + 6)] = 255
    result = _tracker().extract(mask)
    assert not result.lost
    assert result.slope != 0.0


def test_empty_mask_is_lost():
    mask = np.zeros((480, 640), dtype=np.uint8)
    result = _tracker().extract(mask)
    assert result.lost
    assert math.isnan(result.offset)


def test_too_few_pixels_is_lost():
    mask = np.zeros((480, 640), dtype=np.uint8)
    mask[470:474, 318:322] = 255   # 只有 16 个像素
    result = _tracker(min_pixels=200).extract(mask)
    assert result.lost


def test_wide_blob_is_rejected():
    """人腿/背包在横带里是一大块，不是线，不能当线跟。"""
    mask = np.zeros((480, 640), dtype=np.uint8)
    mask[:, 250:450] = 255          # 200px 宽的黑块，贯穿整幅
    result = _tracker().extract(mask)
    assert result.lost
    assert math.isnan(result.offset)


def test_blob_in_single_band_is_rejected():
    """只在一个横带里出现的黑斑（阴影/反光）不算线。"""
    mask = np.zeros((480, 640), dtype=np.uint8)
    mask[460:470, 300:330] = 255    # 只有靠近车头的一小块
    result = _tracker().extract(mask)
    assert result.lost


def test_narrow_line_beside_wide_blob_still_tracked():
    """旁边有宽带（人影）时，细线本身不受影响。"""
    mask = np.zeros((480, 640), dtype=np.uint8)
    mask[:, 100:400] = 255          # 宽带干扰
    mask[:, 520:540] = 255          # 右侧细线
    result = _tracker().extract(mask)
    assert not result.lost
    assert result.offset > 0.4


def test_offset_never_exceeds_one():
    mask = np.zeros((480, 640), dtype=np.uint8)
    mask[:, 0:8] = 255
    result = _tracker().extract(mask)
    assert -1.0 <= result.offset <= 1.0


def test_qr_json_with_all_fields_is_valid():
    payload = parse_qr_payload(
        '{"order_id":"A03","consignee":"zhang_san","destination":"door_3"}')
    assert payload.valid
    assert payload.is_json
    assert payload.data['destination'] == 'door_3'
    assert payload.missing == []


def test_qr_missing_field_is_invalid():
    payload = parse_qr_payload('{"order_id":"A03","destination":"door_3"}')
    assert not payload.valid
    assert payload.missing == ['consignee']


def test_qr_empty_value_counts_as_missing():
    payload = parse_qr_payload(
        '{"order_id":"A03","consignee":"","destination":"door_3"}')
    assert not payload.valid
    assert 'consignee' in payload.missing


def test_plain_text_allowed_by_default():
    payload = parse_qr_payload('door_3')
    assert payload.valid
    assert payload.data == {'raw': 'door_3'}
    assert not payload.is_json


def test_plain_text_can_be_rejected():
    payload = parse_qr_payload('door_3', allow_plain_text=False)
    assert not payload.valid


def test_json_array_is_invalid():
    payload = parse_qr_payload('[1, 2, 3]')
    assert not payload.valid
    assert payload.data == {'raw': '[1, 2, 3]'}


def test_empty_payload():
    payload = parse_qr_payload('   ')
    assert not payload.valid
    assert payload.json_text == '{}'


def test_required_fields_default():
    assert DEFAULT_REQUIRED_FIELDS == ('order_id', 'consignee', 'destination')


def test_summary_is_sorted_by_business_order():
    payload = parse_qr_payload(
        '{"weight_kg":1.5,"destination":"door_3","order_id":"A03",'
        '"consignee":"zhang_san"}')
    text = payload.summary()
    assert text.index('order_id') < text.index('consignee')
    assert text.index('consignee') < text.index('destination')
    assert text.index('destination') < text.index('weight_kg')


# ----------------------------------------------------------------------
# 双白线（蓝底）巡线：左右各一条，保持在两线之间
# ----------------------------------------------------------------------
def _dual_tracker(**kwargs):
    params = dict(num_bands=10, band_height_px=12, min_pixels=300,
                  max_slope=1.5)
    params.update(kwargs)
    return DualLineTracker(**params)


def _dual_mask(width=320, height=240, left=120, right=200, line_w=4,
               y_top=0, y_bottom=None):
    mask = np.zeros((height, width), dtype=np.uint8)
    if y_bottom is None:
        y_bottom = height
    for x_center in (left, right):
        if x_center is None:
            continue
        x0 = int(round(x_center - line_w / 2.0))
        mask[y_top:y_bottom, x0:x0 + line_w] = 255
    return mask


def test_dual_centered_corridor_offset_zero():
    result = _dual_tracker().extract(_dual_mask())
    assert not result.lost
    assert abs(result.offset) < 0.02
    assert result.gap_px == pytest.approx(80.0, abs=1.0)
    assert result.bottom_x == pytest.approx(160.0, abs=1.0)
    assert result.fallback_side == ''
    assert result.bands_used >= 5


def test_dual_shifted_corridor_positive_offset():
    # 两条线整体偏右：中线 220，画面中心 160 -> offset ≈ +0.375
    result = _dual_tracker().extract(_dual_mask(left=180, right=260))
    assert not result.lost
    assert result.offset == pytest.approx(0.375, abs=0.03)


def test_dual_offset_is_clamped():
    assert DualLineTracker._offset(-100.0, 320) == -1.0
    assert DualLineTracker._offset(1000.0, 320) == 1.0
    assert DualLineTracker._offset(160.0, 320) == 0.0


def test_dual_single_line_fallback_uses_remembered_gap():
    tracker = _dual_tracker()
    first = tracker.extract(_dual_mask())
    assert not first.lost
    # 左线被挡住，只剩右线：用记住的 80px 线距推算中线仍在 160
    result = tracker.extract(_dual_mask(left=None, right=200))
    assert not result.lost
    assert result.fallback_side == 'right'
    assert result.bottom_x == pytest.approx(160.0, abs=1.5)
    assert abs(result.offset) < 0.02


def test_dual_single_line_without_history_is_lost():
    result = _dual_tracker().extract(_dual_mask(left=None, right=200))
    assert result.lost


def test_dual_wide_blob_is_rejected():
    mask = np.zeros((240, 320), dtype=np.uint8)
    mask[:, 60:260] = 255  # 一大块白色（反光/纸张），不是线
    result = _dual_tracker().extract(mask)
    assert result.lost


def test_dual_too_few_bands_is_lost():
    # 两条线只露出画面最底下 20px（< min_bands 条横带）
    result = _dual_tracker().extract(
        _dual_mask(y_top=220, y_bottom=240))
    assert result.lost
    assert result.bands_used < 3


def test_dual_too_few_pixels_is_lost():
    mask = np.zeros((240, 320), dtype=np.uint8)
    mask[238:240, 158:162] = 255  # 总共 8 个像素，低于 min_pixels
    assert _dual_tracker().extract(mask).lost


def test_dual_gap_too_small_is_lost():
    # 两条线挨得太近（gap 10px < 0.12*320），当成一条粗线/干扰
    result = _dual_tracker().extract(_dual_mask(left=150, right=160))
    assert result.lost


def test_dual_empty_mask_is_lost():
    assert _dual_tracker().extract(
        np.zeros((240, 320), dtype=np.uint8)).lost
    assert _dual_tracker().extract(np.zeros((0, 0), dtype=np.uint8)).lost
