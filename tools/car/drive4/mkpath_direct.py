#!/usr/bin/env python3
# mkpath_direct.py —— 单段路线生成：起点 → 指定点（如泊车位前的预备位）
#
# 换场地/重新扫图后，route_direct_park.json 里的坐标和路径全部作废，
# 录完 start / park_standoff 两个航点后用这个脚本重新生成。
#
# 与 mkpath_v5.py 同一套离墙加权 Dijkstra/净空逻辑，只是只规划一段，
# 输出格式与 drive_v5.py 完全兼容（单 leg 的 JSON 列表）。
#
# 用法（车上）：
#   python3 ~/drive4/mkpath_direct.py --start start --goal park_standoff \
#       --out ~/drive4/route_direct_park.json
#   # 不依赖 waypoints.yaml，直接给坐标（yaw 用度）：
#   python3 ~/drive4/mkpath_direct.py --start-xy 0.40 2.05 \
#       --goal-xy -1.24 0.09 --goal-yaw -157 --out ~/drive4/route_direct_park.json
#
# 打印 leg 长度 / 最小净空；NO_PATH 时把 --minc 从 0.16 往下降（0.15 → 0.14），
# 但先看场地真实缝隙，别为了出路径把净空压到车体半宽以下。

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
DEF_OUT = os.path.join(HOME, 'drive4/route_direct_park.json')

ap = argparse.ArgumentParser()
ap.add_argument('--map', default=DEF_MAP)
ap.add_argument('--wp', default=DEF_WP)
ap.add_argument('--out', default=DEF_OUT)
ap.add_argument('--start', default=None, help='起点航点名（waypoints.yaml）')
ap.add_argument('--goal', default=None, help='终点航点名（waypoints.yaml，yaw 取录制值）')
ap.add_argument('--start-xy', nargs=2, type=float, default=None, metavar=('X', 'Y'))
ap.add_argument('--goal-xy', nargs=2, type=float, default=None, metavar=('X', 'Y'))
ap.add_argument('--goal-yaw', type=float, default=None, help='终点朝向，单位度（仅配合 --goal-xy）')
ap.add_argument('--minc', type=float, default=0.16, help='起点/中途允许的最小净空（米）')
ap.add_argument('--goal-minc', type=float, default=0.10, help='终点吸附允许的最小净空（米）')
ap.add_argument('--wall-weight', type=float, default=0.40, help='离墙加权系数')
ap.add_argument('--vmax', type=float, default=0.06, help='这一段写进 JSON 的巡航速度（m/s）')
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

free = pgm >= 250
trav = free                                    # unknown 不可通行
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


# ---------- 起终点 ----------
wp = {}
if os.path.exists(a.wp):
    wp = (yaml.safe_load(open(a.wp)) or {}).get('waypoints', {})

if a.start_xy:
    sx, sy = a.start_xy
elif a.start and a.start in wp:
    sx, sy = float(wp[a.start]['x']), float(wp[a.start]['y'])
else:
    print('START_MISSING 需要 --start <航点名> 或 --start-xy X Y（当前 waypoints.yaml: %s）'
          % ', '.join(wp.keys()))
    sys.exit(1)

if a.goal_xy:
    gx, gy = a.goal_xy
    gyaw = math.radians(a.goal_yaw) if a.goal_yaw is not None else 0.0
elif a.goal and a.goal in wp:
    gx, gy = float(wp[a.goal]['x']), float(wp[a.goal]['y'])
    gyaw = float(wp[a.goal]['yaw'])
else:
    print('GOAL_MISSING 需要 --goal <航点名> 或 --goal-xy X Y [--goal-yaw 度]（当前 waypoints.yaml: %s）'
          % ', '.join(wp.keys()))
    sys.exit(1)

print('start=(%.3f,%.3f) goal=(%.3f,%.3f,%.0fdeg)' % (sx, sy, gx, gy, math.degrees(gyaw)), flush=True)

res_pl = plan((sx, sy), (gx, gy))
if res_pl is None:
    print('NO_PATH at minc=%.2f —— 把 --minc 降到 0.15/0.14 再试，先确认场地真实缝隙' % a.minc)
    sys.exit(2)
pts, s_shift, g_shift = res_pl
P = np.array(pts, dtype=float)
S = smooth(P, 5, 3)
bad = [clearance_at(x, y) for x, y in S]
if min(bad) < a.minc * 0.9:
    print('smooth rejected min_clear=%.3f（用未平滑路径）' % min(bad), flush=True)
    S = P
if math.hypot(S[-1, 0] - gx, S[-1, 1] - gy) > 0.03:
    S = np.vstack([S, np.array([gx, gy])])
if math.hypot(S[0, 0] - sx, S[0, 1] - sy) > 0.03:
    S = np.vstack([np.array([sx, sy]), S])
R = resample(S, 0.05)
clr = [clearance_at(x, y) for x, y in R]
occlr = [occ_clearance_at(x, y) for x, y in R]
kmin = int(np.argmin(occlr))
L = sum(np.hypot(*(R[k] - R[k - 1])) for k in range(1, len(R)))
print('leg len=%.2fm min_clear=%.3f min_wall=%.3f at (%.2f,%.2f) pts=%d snap start=%.2f goal=%.2f'
      % (L, min(clr), min(occlr), R[kmin, 0], R[kmin, 1], len(R), s_shift, g_shift), flush=True)

out = [{
    'leg': 1,
    'goal': [float(gx), float(gy), float(gyaw)],
    'pts': [[round(float(x), 3), round(float(y), 3)] for x, y in R],
    'clr': [round(float(v), 3) for v in occlr],
    'vmax': float(a.vmax),
}]
os.makedirs(os.path.dirname(a.out), exist_ok=True)
json.dump(out, open(a.out, 'w'))
print('saved %s' % a.out, flush=True)
