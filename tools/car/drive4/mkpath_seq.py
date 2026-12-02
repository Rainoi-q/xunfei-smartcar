#!/usr/bin/env python3
# mkpath_seq.py —— 任意顺序多点路线生成（起点→1→2→…→N）
#
# 与 mkpath_v5.py 同一套离墙加权 Dijkstra / 净空 / 平滑逻辑，区别：
#   - 航点顺序由命令行给，想连几个点都行；
#   - 默认只在最后一个点对齐朝向（中途点直接穿过），--align all 则每点都对齐；
#   - 输出格式与 drive_v5.py 完全兼容。
#
# 用法（车上）：
#   python3 ~/drive4/mkpath_seq.py --route start dock_1 dock_2 dock_3 dock_4 dock_5 \
#           --out ~/drive4/route_5pts.json --minc 0.15
#
#   # 每个点都停车摆正（慢，但每个点姿态精确）：
#   python3 ~/drive4/mkpath_seq.py --route start dock_1 dock_2 dock_3 dock_4 dock_5 \
#           --out ~/drive4/route_5pts.json --align all
#
# 航点名必须存在于 waypoints.yaml 的 waypoints: 段。打印每段的
# len / min_clear / min_wall；NO_PATH 时先看是第几段，再考虑 --minc 0.14。

import argparse
import heapq
import json
import math
import os
import sys

import numpy as np
import cv2
import yaml

HOME = os.path.expanduser('~')
DEF_MAP = os.path.join(HOME, 'wheeltec_ros2/install/wheeltec_nav2/share/wheeltec_nav2/map/WHEELTEC.yaml')
DEF_WP = os.path.join(HOME, 'smartcar_ws/src/smartcar_bringup/config/waypoints.yaml')
DEF_OUT = os.path.join(HOME, 'drive4/route_seq.json')

ap = argparse.ArgumentParser()
ap.add_argument('--route', nargs='+', required=True, help='航点顺序，如 start dock_1 dock_2 …')
ap.add_argument('--map', default=DEF_MAP)
ap.add_argument('--wp', default=DEF_WP)
ap.add_argument('--out', default=DEF_OUT)
ap.add_argument('--minc', type=float, default=0.15, help='起点/中途允许的最小净空（米）')
ap.add_argument('--goal-minc', type=float, default=0.10, help='终点吸附允许的最小净空（米）')
ap.add_argument('--wall-weight', type=float, default=0.40, help='离墙加权系数')
ap.add_argument('--vmax', type=float, default=0.06, help='写进 JSON 的巡航速度（m/s）')
ap.add_argument('--align', choices=['final', 'all', 'none'], default='final',
                help='到点对齐朝向：final=只在最后一点（默认），all=每点，none=都不对齐')
a = ap.parse_args()

# ---------- 地图 ----------
meta = yaml.safe_load(open(a.map))
img = meta['image']
img_path = img if img.startswith('/') else os.path.dirname(a.map) + '/' + img
pgm = cv2.imread(img_path, cv2.IMREAD_GRAYSCALE)
if pgm is None:
    print('MAP_LOAD_FAIL %s' % img_path)
    sys.exit(1)
H, W = pgm.shape
res = float(meta['resolution'])
ox, oy = float(meta['origin'][0]), float(meta['origin'][1])

trav = pgm >= 250                      # unknown 不可通行
dist = cv2.distanceTransform(trav.astype(np.uint8), cv2.DIST_L2, 5) * res
occ = pgm < 100
d_occ = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5) * res
passable = trav & (dist >= a.minc)

print('map=%s %dx%d res=%.3f minc=%.2f passable=%d'
      % (img_path, H, W, res, a.minc, int(passable.sum())), flush=True)


def w2c(x, y):
    return (H - 1 - int(round((y - oy) / res)), int(round((x - ox) / res)))


def c2w(r, c):
    return (c * res + ox, (H - 1 - r) * res + oy)


def nearest_passable(r0, c0, max_rad=40, min_clear=None):
    ok = trav & (dist >= min_clear) if min_clear is not None else passable
    if 0 <= r0 < H and 0 <= c0 < W and ok[r0, c0]:
        return r0, c0, 0.0
    best = None
    for rad in range(1, max_rad + 1):
        r_lo, r_hi = max(0, r0 - rad), min(H, r0 + rad + 1)
        c_lo, c_hi = max(0, c0 - rad), min(W, c0 + rad + 1)
        for rr in range(r_lo, r_hi):
            for cc in (c_lo, c_hi - 1):
                if ok[rr, cc]:
                    dd = math.hypot(rr - r0, cc - c0)
                    if best is None or dd < best[0]:
                        best = (dd, rr, cc)
        for cc in range(c_lo, c_hi):
            for rr in (r_lo, r_hi - 1):
                if ok[rr, cc]:
                    dd = math.hypot(rr - r0, cc - c0)
                    if best is None or dd < best[0]:
                        best = (dd, rr, cc)
        if best is not None:
            return best[1], best[2], best[0] * res
    return None


def plan(p, q):
    r0, c0 = w2c(*p)
    r1, c1 = w2c(*q)
    if not (0 <= r0 < H and 0 <= c0 < W and 0 <= r1 < H and 0 <= c1 < W):
        return None
    s = nearest_passable(r0, c0, 40, None)
    g = nearest_passable(r1, c1, 40, a.goal_minc)
    if s is None or g is None:
        return None
    r0, c0, s_shift = s
    r1, c1, g_shift = g
    INF = 1e18
    D = np.full((H, W), INF)
    D[r0, c0] = 0.0
    prev = {}
    pq = [(0.0, r0, c0)]
    nb = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1),
          (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
    while pq:
        d, r, c = heapq.heappop(pq)
        if d > D[r, c]:
            continue
        if (r, c) == (r1, c1):
            break
        for dr, dc, w in nb:
            rr, cc = r + dr, c + dc
            if 0 <= rr < H and 0 <= cc < W and passable[rr, cc]:
                cl = max(float(dist[rr, cc]), 0.05)
                nd = d + w * res * (1.0 + (a.wall_weight / cl) ** 3)
                if nd < D[rr, cc]:
                    D[rr, cc] = nd
                    prev[(rr, cc)] = (r, c)
                    heapq.heappush(pq, (nd, rr, cc))
    if D[r1, c1] >= INF:
        return None
    cells = [(r1, c1)]
    cur = (r1, c1)
    while cur != (r0, c0):
        cur = prev[cur]
        cells.append(cur)
    cells.reverse()
    return [c2w(r, c) for r, c in cells], s_shift, g_shift


def smooth(pts, win=5, iters=3):
    P = np.array(pts, dtype=float)
    out = P.copy()
    for _ in range(iters):
        Q = out.copy()
        for i in range(1, len(out) - 1):
            aa = max(0, i - win // 2)
            bb = min(len(out), i + win // 2 + 1)
            Q[i] = out[aa:bb].mean(axis=0)
        out = Q
    return out


def clearance_at(x, y):
    r, c = w2c(x, y)
    if not (0 <= r < H and 0 <= c < W):
        return -1.0
    return float(dist[r, c])


def occ_clearance_at(x, y):
    r, c = w2c(x, y)
    if not (0 <= r < H and 0 <= c < W):
        return 0.0
    return float(d_occ[r, c])


def resample(P, step=0.05):
    R = [P[0]]
    acc = 0.0
    for k in range(1, len(P)):
        d = np.hypot(*(P[k] - P[k - 1]))
        acc += d
        if acc >= step:
            R.append(P[k])
            acc = 0.0
    if np.hypot(*(R[-1] - P[-1])) > 0.02:
        R.append(P[-1])
    return np.array(R)


# ---------- 航点 ----------
wp = (yaml.safe_load(open(a.wp)) or {}).get('waypoints', {})
missing = [n for n in a.route if n not in wp]
if missing:
    print('WP_MISSING %s（waypoints.yaml 里有: %s）' % (', '.join(missing), ', '.join(wp.keys())))
    sys.exit(1)

names = a.route
out = []
for i in range(len(names) - 1):
    na, nb = names[i], names[i + 1]
    p = (float(wp[na]['x']), float(wp[na]['y']))
    q = (float(wp[nb]['x']), float(wp[nb]['y']))
    res_pl = plan(p, q)
    if res_pl is None:
        print('leg%d NO_PATH %s -> %s at minc=%.2f' % (i + 1, na, nb, a.minc), flush=True)
        sys.exit(2)
    pts, s_shift, g_shift = res_pl
    P = np.array(pts, dtype=float)
    S = smooth(P, 5, 3)
    bad = [clearance_at(x, y) for x, y in S]
    if min(bad) < a.minc * 0.9:
        print('leg%d smooth rejected min_clear=%.3f（用未平滑路径）' % (i + 1, min(bad)), flush=True)
        S = P
    if math.hypot(S[-1, 0] - q[0], S[-1, 1] - q[1]) > 0.03:
        S = np.vstack([S, np.array(q)])
    if math.hypot(S[0, 0] - p[0], S[0, 1] - p[1]) > 0.03:
        S = np.vstack([np.array(p), S])
    R = resample(S, 0.05)
    clr = [clearance_at(x, y) for x, y in R]
    occlr = [occ_clearance_at(x, y) for x, y in R]
    kmin = int(np.argmin(occlr))
    L = sum(np.hypot(*(R[k] - R[k - 1])) for k in range(1, len(R)))

    last = (i == len(names) - 2)
    if a.align == 'all' or (a.align == 'final' and last):
        goal_yaw = float(wp[nb]['yaw'])
    else:
        goal_yaw = None

    print('leg%d %s->%s len=%.2fm min_clear=%.3f min_wall=%.3f at (%.2f,%.2f) pts=%d snap %.2f/%.2f yaw=%s'
          % (i + 1, na, nb, L, min(clr), min(occlr), R[kmin, 0], R[kmin, 1], len(R),
             s_shift, g_shift, ('%.0fdeg' % math.degrees(goal_yaw)) if goal_yaw is not None else 'SKIP'),
          flush=True)
    out.append({
        'leg': i + 1,
        'goal': [float(q[0]), float(q[1]), goal_yaw],
        'pts': [[round(float(x), 3), round(float(y), 3)] for x, y in R],
        'clr': [round(float(v), 3) for v in occlr],
        'vmax': float(a.vmax),
    })

os.makedirs(os.path.dirname(a.out), exist_ok=True)
json.dump(out, open(a.out, 'w'))
print('saved %s (%d legs)' % (a.out, len(out)), flush=True)
