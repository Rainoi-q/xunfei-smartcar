"""车位检测 v8（摄像头辅助泊车用）
近边用 RANSAC 拟合近水平白线（胶带近边可能倾斜 1..15°，逐行长串法会失败）。
- 白掩膜：V>=190 且 S<=60
- 踢脚线行 base_row：0.60h..0.82h 带内白像素最多的行（此带内必是墙脚白带；上面还有
  窗框/幕布等长白线，不能放宽到 0.55h）
- 地板区（base_row+9 以下）白像素做 RANSAC: y = a*x + b, |a|<=0.12, 内点 2.5px
- 要求: 内点>=150, 150<=跨度<=0.75w, 不触边, 中点 y>=base_row+25
- mx = 内点跨度中点(横移误差信号), slope = a (航向误差信号, |slope|<=0.007 视为摆正)
- 侧线/灭点保留为诊断(不参与控制)
返回 dict: valid, mx, slope, y_edge, x0, x1, gan, base_row, slopeL, slopeR, vpx..., clipL, clipR
找不到返回 None
"""
import numpy as np
import cv2


def _runs(mask_row):
    xs = np.nonzero(mask_row)[0]
    if len(xs) == 0:
        return []
    brk = np.nonzero(np.diff(xs) > 1)[0]
    starts = np.r_[0, brk + 1]
    ends = np.r_[brk, len(xs) - 1]
    return [(int(xs[s]), int(xs[e])) for s, e in zip(starts, ends)]


def find_bay(img, debug_path=None, seed=0):
    h, w = img.shape[:2]
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    S = hsv[:, :, 1].astype(int)
    V = hsv[:, :, 2].astype(int)
    white = (V >= 190) & (S <= 60)

    rowcnt = white.sum(axis=1)
    # 2026-12-01：相机安装视角下墙脚白带在 ~0.60-0.65h（旧 0.68 会落到车位近边线上，
    # 导致近边线被 base_row+25 规则误杀）。0.60 起仍低于海报/窗框等长白线。
    lo, hi = int(h * 0.60), int(h * 0.82)
    base_row = int(np.argmax(rowcnt[lo:hi]) + lo)

    yfrom = base_row + 9
    m = np.zeros_like(white)
    m[yfrom:, :] = white[yfrom:, :]
    ys, xs = np.nonzero(m)
    if len(xs) < 300:
        return None

    rng = np.random.default_rng(seed)
    best = None
    N = len(xs)
    for _ in range(800):
        i = rng.integers(0, N, 2)
        x1, y1 = int(xs[i[0]]), int(ys[i[0]])
        x2, y2 = int(xs[i[1]]), int(ys[i[1]])
        if x1 == x2:
            continue
        a = (y2 - y1) / (x2 - x1)
        if abs(a) > 0.12:
            continue
        b = y1 - a * x1
        res = np.abs(ys - (a * xs + b))
        inl = res <= 2.5
        n = int(inl.sum())
        if n < 150:
            continue
        xs_in = xs[inl]
        xa, xb = int(xs_in.min()), int(xs_in.max())
        span = xb - xa + 1
        if span < 150 or span > 0.75 * w:
            continue
        if xa <= 1 or xb >= w - 2:
            continue
        mx = 0.5 * (xa + xb)
        ym = a * mx + b
        if ym < base_row + 25:
            continue
        if best is None or n > best[0]:
            best = (n, a, b)
    if best is None:
        return None
    # 内点精修两轮
    for _ in range(2):
        n, a, b = best
        res = np.abs(ys - (a * xs + b))
        inl = res <= 2.5
        if inl.sum() < 20:
            return None
        A = np.vstack([xs[inl], np.ones(inl.sum())]).T
        coef, *_ = np.linalg.lstsq(A, ys[inl], rcond=None)
        a, b = float(coef[0]), float(coef[1])
        res = np.abs(ys - (a * xs + b))
        best = (int((res <= 2.5).sum()), a, b)
    n, a, b = best
    inl = np.abs(ys - (a * xs + b)) <= 2.5
    xsel = xs[inl]
    span = int(xsel.max() - xsel.min()) + 1
    if span < 150 or span > 0.75 * w:
        return None
    x0, x1 = int(xsel.min()), int(xsel.max())
    if x0 <= 1 or x1 >= w - 2:
        return None
    mx = 0.5 * (x0 + x1)
    ym = a * mx + b
    if ym < base_row + 25:
        return None
    out = {'valid': True, 'mx': float(mx), 'slope': float(a), 'y_edge': int(round(ym)),
           'x0': x0, 'x1': x1, 'gan': int(n), 'base_row': int(base_row),
           'clipL': x0 <= 1, 'clipR': x1 >= w - 2}

    # 侧线/灭点诊断（近边上方 5..38 行细白串）
    lefts, rights = [], []
    ytop = max(0, int(ym) - 43)
    for y in range(int(ym) - 5, ytop, -1):
        for p, q in _runs(white[y]):
            wdt = q - p + 1
            if not (2 <= wdt <= 12):
                continue
            xc = 0.5 * (p + q)
            if xc < mx - 40:
                lefts.append((y, xc))
            elif xc > mx + 40:
                rights.append((y, xc))
    out['nL'], out['nR'] = len(lefts), len(rights)
    if len(lefts) >= 6 and len(rights) >= 6:
        def agg(pts):
            uy = np.unique([p[0] for p in pts])
            return uy, np.array([np.mean([p[1] for p in pts if p[0] == y]) for y in uy])
        uyL, axL = agg(lefts)
        uyR, axR = agg(rights)
        if len(uyL) >= 5 and len(uyR) >= 5:
            cl = np.polyfit(uyL, axL, 1)
            cr = np.polyfit(uyR, axR, 1)
            out['slopeL'], out['slopeR'] = float(cl[0]), float(cr[0])
            if abs(cl[0] - cr[0]) > 1e-3:
                yv = (cr[1] - cl[1]) / (cl[0] - cr[0])
                xv = cl[0] * yv + cl[1]
                if 0.3 * h < yv < ym + 60 and -0.3 * w < xv < 1.3 * w:
                    out['vpx'], out['vpy'] = float(xv), float(yv)

    if debug_path:
        vis = img.copy()
        xs_line = np.array([x0, x1])
        ys_line = a * xs_line + b
        cv2.line(vis, (x0, int(ys_line[0])), (x1, int(ys_line[1])), (0, 0, 255), 2)
        cv2.circle(vis, (int(mx), int(ym)), 5, (0, 0, 255), -1)
        cv2.line(vis, (0, base_row), (w - 1, base_row), (0, 255, 255), 1)
        if 'vpx' in out and 0 <= out['vpx'] < w and 0 <= out['vpy'] < h:
            cv2.circle(vis, (int(out['vpx']), int(out['vpy'])), 6, (255, 255, 0), -1)
        cv2.line(vis, (w // 2, 0), (w // 2, h - 1), (255, 0, 255), 1)
        cv2.line(vis, (0, yfrom), (w - 1, yfrom), (0, 255, 0), 1)
        cv2.imwrite(debug_path, vis, [cv2.IMWRITE_JPEG_QUALITY, 88])
    return out


if __name__ == '__main__':
    import sys
    src = sys.argv[1] if len(sys.argv) > 1 else '/tmp/servo1.jpg'
    dbg = sys.argv[2] if len(sys.argv) > 2 and sys.argv[2] != '-' else None
    im = cv2.imread(src)
    print(find_bay(im, dbg))
