"""视觉感知的纯算法部分（不依赖 ROS，可在电脑上单独测试）。

包含两块：
    LineTracker   从二值掩膜中提取巡线横向偏移，带自下而上的跟踪与直线拟合。
    parse_qr_payload  把二维码原文解析成多字段 JSON，并校验必填字段。

设计原则：
    - 这里不 import cv2 / rclpy，方便用 pytest 在 Windows/Ubuntu 上直接跑。
    - 掩膜的二值化（灰度阈值 / HSV）由节点负责，本模块只吃 numpy 数组。
"""

import json
import math
from dataclasses import dataclass, field

import numpy as np


# ----------------------------------------------------------------------
# 巡线
# ----------------------------------------------------------------------
@dataclass
class LineResult:
    """一帧的巡线结果。"""

    offset: float = math.nan       # [-1, 1]，正=线在画面右侧；丢失为 NaN
    lost: bool = True
    bottom_x: float = math.nan     # 拟合出的画面底边中线 x 像素
    slope: float = 0.0             # dx/dy（向上为正方向），正值表示线向右斜
    points: list = field(default_factory=list)  # [(x, y_up)] y 以 ROI 底边为 0
    bands_used: int = 0


class LineTracker:
    """自下而上的分带跟踪器。

    相比“整块区域取平均”，分带跟踪的好处：
        1. 弯道时只相信靠近车头的线，远处噪点不影响；
        2. 遇到白线/反光形成的碎块，按“离上一带最近”选择，不会把路沿算进去；
        3. 能给出斜率，便于下游做前馈转向。
    """

    def __init__(self, num_bands=10, band_height_px=12, min_pixels=300,
                 min_run_width=3, max_center_jump=0.30, max_slope=1.5,
                 max_run_width_ratio=0.20, min_bands=3):
        self.num_bands = max(2, int(num_bands))
        self.band_height_px = max(2, int(band_height_px))
        self.min_pixels = max(0, int(min_pixels))
        self.min_run_width = max(1, int(min_run_width))
        self.max_center_jump = float(max_center_jump)   # 占画宽比例
        self.max_slope = float(max_slope)
        # 一条线在任一横带里都是“细长”的；整条腿/背包/人影是“宽带”。
        # 超过画宽这个比例的 run 直接丢弃，防止车把路人当成线去追。
        self.max_run_width_ratio = float(max_run_width_ratio)
        # 至少要在这么多条横带里都看到线，才认为真的有线（单块黑斑不算）。
        self.min_bands = max(1, int(min_bands))

    def extract(self, mask):
        """mask: (H, W) 的 bool / uint8 二值图（非 0 为线）。返回 LineResult。"""
        mask = np.asarray(mask)
        if mask.ndim != 2 or mask.size == 0:
            return LineResult()

        height, width = mask.shape
        total = int(np.count_nonzero(mask))
        if total < self.min_pixels:
            return LineResult()

        band_h = min(self.band_height_px,
                     max(4, height // self.num_bands))
        max_jump = max(8.0, self.max_center_jump * width)
        max_run_width = max(self.min_run_width,
                            int(self.max_run_width_ratio * width))

        prev_center = width / 2.0
        points = []
        masses = []

        i = 0
        while True:
            y1 = height - i * band_h
            y0 = max(0, y1 - band_h)
            if y1 <= y0:
                break
            i += 1

            band = mask[y0:y1, :]
            col = band.sum(axis=0).astype(np.float32)
            min_col = max(1, int(round((y1 - y0) * 0.20)))
            runs = self._find_runs(col >= min_col)
            if not runs:
                continue

            candidates = []
            for start, end in runs:
                width_px = end - start + 1
                if width_px < self.min_run_width:
                    continue
                if width_px > max_run_width:
                    continue  # 太宽，是腿/背包/影子，不是线
                mass = float(col[start:end + 1].sum())
                if mass <= 0.0:
                    continue
                xs = np.arange(start, end + 1, dtype=np.float32)
                center = float((col[start:end + 1] * xs).sum() / mass)
                jump = abs(center - prev_center)
                if i > 1 and jump > max_jump:
                    continue  # 突然跳到另一条线/路沿，丢弃
                candidates.append((jump, -mass, center, mass))

            if not candidates:
                continue
            candidates.sort(key=lambda item: (item[0], item[1]))
            _, _, center, mass = candidates[0]
            prev_center = center

            y_img = (y0 + y1) / 2.0
            points.append((center, float(height - y_img)))
            masses.append(mass)

        if not points:
            return LineResult(bands_used=0)
        if len(points) < self.min_bands:
            return LineResult(bands_used=len(points))

        if len(points) >= 2:
            ys = np.array([p[1] for p in points], dtype=np.float64)
            xs = np.array([p[0] for p in points], dtype=np.float64)
            ws = np.sqrt(np.array(masses, dtype=np.float64))
            # 加权最小二乘：x = slope * y + intercept
            try:
                slope, intercept = np.polyfit(ys, xs, 1, w=ws)
            except (np.linalg.LinAlgError, ValueError):
                slope, intercept = 0.0, float(points[0][0])
            if not math.isfinite(slope) or abs(slope) > self.max_slope:
                slope = 0.0
                intercept = float(np.average(xs, weights=ws))
            bottom_x = float(intercept)
        else:
            bottom_x = float(points[0][0])
            slope = 0.0

        offset = (bottom_x - width / 2.0) / (width / 2.0)
        offset = max(-1.0, min(1.0, offset))
        return LineResult(
            offset=offset,
            lost=False,
            bottom_x=bottom_x,
            slope=float(slope),
            points=points,
            bands_used=len(points),
        )

    @staticmethod
    def _find_runs(flags):
        """返回 True 连续段的 [start, end] 闭区间列表。"""
        return find_runs(flags)


def find_runs(flags):
    """返回 True 连续段的 [start, end] 闭区间列表。"""
    flags = np.asarray(flags, dtype=bool)
    if not flags.any():
        return []
    padded = np.concatenate(([False], flags, [False]))
    diff = np.diff(padded.astype(np.int8))
    starts = np.flatnonzero(diff == 1)
    ends = np.flatnonzero(diff == -1) - 1
    return list(zip(starts.tolist(), ends.tolist()))


# ----------------------------------------------------------------------
# 双白线（蓝底）巡线：左右各一条线，保持在两线之间
# ----------------------------------------------------------------------
@dataclass
class DualLineResult:
    """一帧的双线巡线结果。"""

    offset: float = math.nan       # [-1, 1]，正=两线中线在画面右侧
    lost: bool = True
    bottom_x: float = math.nan      # 两线中线在近端（画面下方）的 x 像素
    left_bottom_x: float = math.nan
    right_bottom_x: float = math.nan
    gap_px: float = math.nan        # 近端两条线的像素间距
    slope: float = 0.0              # 两条线斜率的平均（dx/dy，向上为正）
    bands_used: int = 0
    fallback_side: str = ''         # 只看到一条线时，靠哪条线推算中线
    points: list = field(default_factory=list)  # [(x, y_up)] 中线点


class DualLineTracker:
    """蓝底双白线：自下而上分别跟踪左线和右线，取两线中点。

    只在“两条线都看到且间距合理”的横带里建立走廊；之后左右线各自
    按离上一带最近的原则跟踪。如果只剩一条线（另一条被遮挡/出画面），
    用记住的线距推算中线，避免车压线；完全没线才判丢失。
    """

    def __init__(self, num_bands=10, band_height_px=12, min_pixels=300,
                 min_run_width=3, max_run_width_ratio=0.15,
                 max_center_jump=0.10, max_slope=1.5, min_bands=3,
                 min_gap_ratio=0.12, max_gap_ratio=0.95,
                 single_side=True, gap_alpha=0.5):
        # max_center_jump 必须明显小于 min_gap_ratio（都按画宽算），
        # 否则某条线被挡住时，另一条线可能被误当成它，左右装反。
        self.num_bands = max(2, int(num_bands))
        self.band_height_px = max(2, int(band_height_px))
        self.min_pixels = max(0, int(min_pixels))
        self.min_run_width = max(1, int(min_run_width))
        self.max_run_width_ratio = float(max_run_width_ratio)
        self.max_center_jump = float(max_center_jump)
        self.max_slope = float(max_slope)
        self.min_bands = max(1, int(min_bands))
        self.min_gap_ratio = max(0.0, float(min_gap_ratio))
        self.max_gap_ratio = max(self.min_gap_ratio, float(max_gap_ratio))
        self.single_side = bool(single_side)
        self.gap_alpha = min(max(float(gap_alpha), 0.0), 1.0)
        self._gap_px = None  # 最近一次两线都看到时的走廊像素宽度
        self._mid_px = None  # 最近一次走廊中线的 x，用来判断单线是哪一边

    def extract(self, mask):
        """mask: (H, W) 二值图（非 0 = 白线）。返回 DualLineResult。"""
        mask = np.asarray(mask)
        if mask.ndim != 2 or mask.size == 0:
            return DualLineResult()

        height, width = mask.shape
        if int(np.count_nonzero(mask)) < self.min_pixels:
            return DualLineResult()

        band_h = min(self.band_height_px,
                     max(4, height // self.num_bands))
        max_jump = max(8.0, self.max_center_jump * width)
        max_run = max(self.min_run_width,
                      int(self.max_run_width_ratio * width))

        prev = {'left': None, 'right': None}
        pts = {'left': [], 'right': []}
        center_pts = []

        i = 0
        while True:
            y1 = height - i * band_h
            y0 = max(0, y1 - band_h)
            if y1 <= y0:
                break
            i += 1

            band = mask[y0:y1, :]
            col = band.sum(axis=0).astype(np.float32)
            min_col = max(1, int(round((y1 - y0) * 0.20)))
            cands = []
            for start, end in find_runs(col >= min_col):
                run_w = end - start + 1
                if run_w < self.min_run_width or run_w > max_run:
                    continue
                mass = float(col[start:end + 1].sum())
                if mass <= 0.0:
                    continue
                xs = np.arange(start, end + 1, dtype=np.float32)
                center = float((col[start:end + 1] * xs).sum() / mass)
                cands.append((center, mass))
            if not cands:
                continue

            y_up = float(height - (y0 + y1) / 2.0)
            if prev['left'] is None and prev['right'] is None:
                left_c, right_c = self._establish(cands, width)
                if left_c is None:
                    # 本带凑不出合理的左右线对：如果以前记住过走廊宽度，
                    # 允许只跟一条线（另一条被挡住/出画面），靠记忆线距保持居中
                    if not (self.single_side and self._gap_px is not None):
                        continue
                    # 用记住的走廊中线区分左右（车可能在画面里偏一侧）
                    split = (self._mid_px if self._mid_px is not None
                             else width / 2.0)
                    left_c = self._pick(cands, None, split,
                                        'left', max_jump)
                    right_c = self._pick(cands, None, split,
                                         'right', max_jump)
                    if left_c is None and right_c is None:
                        continue
                    if left_c is not None:
                        prev['left'] = left_c[0]
                        pts['left'].append((left_c[0], y_up, left_c[1]))
                    if right_c is not None:
                        prev['right'] = right_c[0]
                        pts['right'].append((right_c[0], y_up, right_c[1]))
                    continue
                prev['left'] = left_c[0]
                prev['right'] = right_c[0]
                pts['left'].append((left_c[0], y_up, left_c[1]))
                pts['right'].append((right_c[0], y_up, right_c[1]))
                center_pts.append(
                    ((left_c[0] + right_c[0]) / 2.0, y_up))
                continue

            # 左线必须在上一条带的右线左侧，右线必须在本次左线右侧，
            # 避免两条线贴在一起或被遮挡时左右互相抢线
            left_c = self._pick(cands, prev['left'], width / 2.0,
                                'left', max_jump, prev['right'])
            bound = left_c[0] if left_c is not None else prev['left']
            right_c = self._pick(cands, prev['right'], width / 2.0,
                                 'right', max_jump, bound)
            if left_c is not None:
                prev['left'] = left_c[0]
                pts['left'].append((left_c[0], y_up, left_c[1]))
            if right_c is not None:
                prev['right'] = right_c[0]
                pts['right'].append((right_c[0], y_up, right_c[1]))
            if left_c is not None and right_c is not None:
                center_pts.append(
                    ((left_c[0] + right_c[0]) / 2.0, y_up))

        fit_l = self._fit(pts['left'])
        fit_r = self._fit(pts['right'])
        bands_used = min(len(pts['left']), len(pts['right']))

        if fit_l is not None and fit_r is not None and center_pts:
            y_near = min(point[1] for point in center_pts)
            left_near = fit_l[0] * y_near + fit_l[1]
            right_near = fit_r[0] * y_near + fit_r[1]
            gap = right_near - left_near
            if not self._gap_ok(gap, width):
                return DualLineResult(lost=True, bands_used=bands_used)
            self._gap_px = (gap if self._gap_px is None
                            else (1.0 - self.gap_alpha) * self._gap_px
                            + self.gap_alpha * gap)
            mid = (left_near + right_near) / 2.0
            self._mid_px = mid
            return DualLineResult(
                offset=self._offset(mid, width), lost=False,
                bottom_x=mid, left_bottom_x=left_near,
                right_bottom_x=right_near, gap_px=gap,
                slope=(fit_l[0] + fit_r[0]) / 2.0,
                bands_used=bands_used, points=center_pts)

        if self.single_side and self._gap_px is not None:
            side = ''
            if fit_l is not None and fit_r is None:
                y_near = min(point[1] for point in pts['left'])
                mid = fit_l[0] * y_near + fit_l[1] + self._gap_px / 2.0
                slope = fit_l[0]
                side = 'left'
            elif fit_r is not None and fit_l is None:
                y_near = min(point[1] for point in pts['right'])
                mid = fit_r[0] * y_near + fit_r[1] - self._gap_px / 2.0
                slope = fit_r[0]
                side = 'right'
            else:
                mid = None
            if mid is not None:
                return DualLineResult(
                    offset=self._offset(mid, width), lost=False,
                    bottom_x=mid, gap_px=self._gap_px,
                    slope=slope, bands_used=max(
                        len(pts['left']), len(pts['right'])),
                    fallback_side=side, points=center_pts)

        return DualLineResult(bands_used=bands_used)

    # ------------------------------------------------------------------
    def _establish(self, cands, width):
        """在一横带里选一对间距合理的左右线（中点尽量靠近画面中心）。"""
        ordered = sorted(cands, key=lambda item: item[0])
        best = None
        for idx in range(len(ordered) - 1):
            left = ordered[idx]
            right = ordered[idx + 1]
            gap = right[0] - left[0]
            if not self._gap_ok(gap, width):
                continue
            score = abs((left[0] + right[0]) / 2.0 - width / 2.0)
            if best is None or score < best[0]:
                best = (score, left, right)
        if best is None:
            return None, None
        return best[1], best[2]

    def _pick(self, cands, prev_center, mid, side, max_jump, bound=None):
        if prev_center is not None:
            # 已知上一条带的位置：只按“离上一条带最近”跟踪，
            # 不再用画面中线切左右（走廊可能整条偏在画面一侧）
            pool = [c for c in cands
                    if abs(c[0] - prev_center) <= max_jump]
            if bound is not None:
                if side == 'left':
                    pool = [c for c in pool if c[0] < bound]
                else:
                    pool = [c for c in pool if c[0] > bound]
            if not pool:
                return None
            return min(pool, key=lambda c: abs(c[0] - prev_center))
        # 冷启动：走廊中线左侧取最靠右的 run，右侧取最靠左的 run
        pool = [c for c in cands
                if (c[0] < mid if side == 'left' else c[0] >= mid)]
        if not pool:
            return None
        if side == 'left':
            return max(pool, key=lambda c: c[0])
        return min(pool, key=lambda c: c[0])

    def _fit(self, points):
        if len(points) < self.min_bands:
            return None
        ys = np.array([p[1] for p in points], dtype=np.float64)
        xs = np.array([p[0] for p in points], dtype=np.float64)
        ws = np.sqrt(np.array([p[2] for p in points], dtype=np.float64))
        try:
            slope, intercept = np.polyfit(ys, xs, 1, w=ws)
        except (np.linalg.LinAlgError, ValueError):
            slope, intercept = 0.0, float(np.average(xs, weights=ws))
        if not math.isfinite(slope) or abs(slope) > self.max_slope:
            slope = 0.0
            intercept = float(np.average(xs, weights=ws))
        return float(slope), float(intercept)

    def _gap_ok(self, gap, width):
        if not math.isfinite(gap):
            return False
        return (self.min_gap_ratio * width <= gap
                <= self.max_gap_ratio * width)

    @staticmethod
    def _offset(mid, width):
        offset = (float(mid) - width / 2.0) / (width / 2.0)
        return max(-1.0, min(1.0, offset))


# ----------------------------------------------------------------------
# 二维码
# ----------------------------------------------------------------------
DEFAULT_REQUIRED_FIELDS = ('order_id', 'consignee', 'destination')


@dataclass
class QrPayload:
    """规范化后的二维码内容。"""

    json_text: str = '{}'          # 发给 /perception/qr_payload 的字符串
    data: dict = field(default_factory=dict)
    valid: bool = False
    missing: list = field(default_factory=list)
    raw: str = ''
    is_json: bool = False

    def summary(self):
        """一行可读摘要，打印到日志 / HUD。"""
        if not self.data:
            return '(empty)'
        order = {
            'order_id': 0, 'consignee': 1, 'destination': 2,
            'priority': 3, 'weight_kg': 4,
        }
        keys = sorted(self.data.keys(), key=lambda k: (order.get(k, 99), str(k)))
        parts = []
        for key in keys:
            value = self.data[key]
            if isinstance(value, float):
                value = ('%.2f' % value).rstrip('0').rstrip('.')
            parts.append('%s=%s' % (key, value))
        return ' '.join(parts)


def parse_qr_payload(raw, required_fields=DEFAULT_REQUIRED_FIELDS,
                     allow_plain_text=True):
    """把二维码原文转成 QrPayload。

    - 合法 JSON 对象：检查 required_fields，缺字段记入 missing；
    - 普通文本：包装成 {"raw": ...}，allow_plain_text=True 时视为有效；
    - 其余（JSON 数组/数字等）：视为无效。
    """
    text = (raw or '').strip()
    required = tuple(required_fields or ())

    if not text:
        return QrPayload(json_text='{}', raw='', valid=False)

    try:
        data = json.loads(text)
        is_json = True
    except (ValueError, TypeError):
        data = None
        is_json = False

    if is_json:
        if not isinstance(data, dict):
            return QrPayload(
                json_text=json.dumps({'raw': text}, ensure_ascii=False),
                data={'raw': text}, valid=False, raw=text, is_json=True)
        missing = [key for key in required
                   if key not in data or data[key] in (None, '')]
        valid = not missing
        json_text = json.dumps(data, ensure_ascii=False, sort_keys=True)
        return QrPayload(json_text=json_text, data=data, valid=valid,
                         missing=missing, raw=text, is_json=True)

    data = {'raw': text}
    json_text = json.dumps(data, ensure_ascii=False, sort_keys=True)
    return QrPayload(json_text=json_text, data=data,
                     valid=bool(allow_plain_text), raw=text, is_json=False)
