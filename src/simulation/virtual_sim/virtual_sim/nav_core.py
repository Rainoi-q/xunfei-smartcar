"""仿真导航的纯逻辑：离墙距离、栅格 A*、路径平滑与纯跟踪。

不依赖 ROS / scipy，本机 pytest 可直接测。地图沿用
virtual_sim.core.load_occupancy_map 的占用语义（行 0 = 地图上边界），
与 nav2 看到的栅格一致。

用途：仿真里没有 nav2，sim_nav 节点用本模块从当前位置规划到车间
航点，再跟着路径发 /cmd_vel，把「扫码 → 去车间」这一段补齐。
"""

import heapq
import math

import numpy as np

INF_CELLS = 1.0e6
_A = 3.0   # 正交步长（chamfer 3-4）
_B = 4.0   # 对角步长


def build_clearance(occupied, resolution):
    """每个栅格到最近占用格的近似距离（米，chamfer 3-4，误差约 5%）。

    占用格本身为 0；8 邻域传播，四周越空旷值越大。
    """
    occupied = np.asarray(occupied, dtype=bool)
    height, width = occupied.shape
    if height == 0 or width == 0:
        return np.zeros_like(occupied, dtype=np.float32)

    dist = np.where(occupied, np.float32(0.0),
                    np.float32(INF_CELLS)).astype(np.float32)

    # 正向：上一行 + 对角/正交，再本行左右扫描
    dist[0] = _scan_row(dist[0], _A)
    for row in range(1, height):
        cur = dist[row]
        prev = dist[row - 1]
        if width > 1:
            cur[1:] = np.minimum(cur[1:], prev[:-1] + _B)
            cur[:-1] = np.minimum(cur[:-1], prev[1:] + _B)
        cur = np.minimum(cur, prev + _A)
        dist[row] = _scan_row(cur, _A)

    # 反向：下一行回传播
    for row in range(height - 2, -1, -1):
        cur = dist[row]
        nxt = dist[row + 1]
        if width > 1:
            cur[1:] = np.minimum(cur[1:], nxt[:-1] + _B)
            cur[:-1] = np.minimum(cur[:-1], nxt[1:] + _B)
        cur = np.minimum(cur, nxt + _A)
        dist[row] = _scan_row(cur, _A)

    return dist / _A * float(resolution)


def _scan_row(row, step):
    """一行内左右方向的最短传播：out[c] = min_k(row[k] + step*|c-k|)。"""
    idx = np.arange(row.size, dtype=np.float32) * float(step)
    left = np.minimum.accumulate(row - idx) + idx
    right = np.minimum.accumulate((row + idx)[::-1])[::-1] - idx
    return np.minimum(left, right)


def world_to_cell(occupancy, x, y):
    """世界坐标 → (row, col)；越界也返回可判定的下标。"""
    res = occupancy.resolution
    ox, oy = occupancy.origin
    height = occupancy.occupied.shape[0]
    return (height - 1 - int(math.floor((y - oy) / res)),
            int(math.floor((x - ox) / res)))


def cell_to_world(occupancy, row, col):
    """(row, col) 格心 → 世界坐标。"""
    res = occupancy.resolution
    ox, oy = occupancy.origin
    height = occupancy.occupied.shape[0]
    return (ox + (col + 0.5) * res,
            oy + (height - 1 - row + 0.5) * res)


def in_bounds(shape, row, col):
    return 0 <= row < shape[0] and 0 <= col < shape[1]


def nearest_allowed(cell, allowed, radius=16):
    """找离 cell 最近的可通行格（车身压线/起点贴墙时兜底）。"""
    r0, c0 = int(cell[0]), int(cell[1])
    for rad in range(0, int(radius) + 1):
        best = None
        best_d = 1e18
        for dr in range(-rad, rad + 1):
            for dc in range(-rad, rad + 1):
                if max(abs(dr), abs(dc)) != rad:
                    continue
                row, col = r0 + dr, c0 + dc
                if in_bounds(allowed.shape, row, col) and allowed[row, col]:
                    score = dr * dr + dc * dc
                    if score < best_d:
                        best_d = score
                        best = (row, col)
        if best is not None:
            return best
    return None


def plan_path(occupancy, start_xy, goal_xy, min_clearance,
              clearance=None, prefer_clearance=0.45,
              max_expand=400000):
    """A* 规划，返回世界坐标点列表；无解返回 None。

    min_clearance：路径点离墙的最小距离（米）。起点/终点被压线时
    会自动找最近的合规格。代价里带离墙惩罚，路径倾向走廊中线。
    """
    if clearance is None:
        clearance = build_clearance(occupancy.occupied,
                                    occupancy.resolution)

    allowed = clearance >= float(min_clearance)
    start_cell = nearest_allowed(world_to_cell(occupancy, *start_xy),
                                 allowed)
    goal_cell = nearest_allowed(world_to_cell(occupancy, *goal_xy),
                                allowed)
    if start_cell is None or goal_cell is None:
        return None
    if start_cell == goal_cell:
        return [tuple(start_xy), tuple(goal_xy)]

    height, width = allowed.shape
    start_key = start_cell
    goal_key = goal_cell

    def heuristic(cell):
        dr = abs(cell[0] - goal_key[0])
        dc = abs(cell[1] - goal_key[1])
        return max(dr, dc) + (math.sqrt(2.0) - 1.0) * min(dr, dc)

    def step_cost(row, col):
        open_ratio = min(float(clearance[row, col]) /
                         max(prefer_clearance, 1e-6), 1.0)
        return 1.0 + 0.8 * (1.0 - open_ratio)

    neighbors = (
        (-1, 0, 1.0), (-1, 1, math.sqrt(2.0)), (0, 1, 1.0),
        (1, 1, math.sqrt(2.0)), (1, 0, 1.0), (1, -1, math.sqrt(2.0)),
        (0, -1, 1.0), (-1, -1, math.sqrt(2.0)))

    open_heap = [(heuristic(start_key), 0.0, start_key[0], start_key[1])]
    best_g = {start_key: 0.0}
    came_from = {}
    expanded = 0

    while open_heap and expanded < max_expand:
        _f, g, row, col = heapq.heappop(open_heap)
        cell = (row, col)
        if g > best_g.get(cell, 1e18) + 1e-9:
            continue
        if cell == goal_key:
            path = _reconstruct(occupancy, came_from, cell,
                                start_xy, goal_xy)
            # 平滑阈值略高于规划阈值：捷径不能比 A* 原路径更贴墙，
            # 给纯跟踪的横向误差留出余量（车拐角时不会擦墙）
            return smooth_path(path, occupancy, clearance,
                               min_clearance * 1.15)
        expanded += 1
        for dr, dc, norm in neighbors:
            nrow, ncol = row + dr, col + dc
            if not in_bounds(allowed.shape, nrow, ncol):
                continue
            if not allowed[nrow, ncol]:
                continue
            ng = g + norm * step_cost(nrow, ncol)
            ncell = (nrow, ncol)
            if ng < best_g.get(ncell, 1e18) - 1e-9:
                best_g[ncell] = ng
                came_from[ncell] = cell
                heapq.heappush(open_heap,
                               (ng + heuristic(ncell), ng, nrow, ncol))
    return None


def _reconstruct(occupancy, came_from, goal_cell, start_xy, goal_xy):
    cells = [goal_cell]
    cell = goal_cell
    while cell in came_from:
        cell = came_from[cell]
        cells.append(cell)
    cells.reverse()
    points = [tuple(start_xy)]
    for row, col in cells:
        points.append(cell_to_world(occupancy, row, col))
    points.append(tuple(goal_xy))
    return points


def smooth_path(points, occupancy, clearance, min_clearance=0.14):
    """贪心捷径：能直线通过就跳过中间点，减少锯齿。"""
    if len(points) <= 2:
        return points
    if clearance is None:
        clearance = build_clearance(occupancy.occupied, occupancy.resolution)
    result = [points[0]]
    index = 0
    while index < len(points) - 1:
        farthest = index + 1
        for probe in range(len(points) - 1, index, -1):
            if _segment_clear(points[index], points[probe], occupancy,
                              clearance, min_clearance):
                farthest = probe
                break
        result.append(points[farthest])
        index = farthest
    return result


def _segment_clear(a, b, occupancy, clearance, min_clearance):
    dist = math.hypot(b[0] - a[0], b[1] - a[1])
    steps = max(2, int(dist / (occupancy.resolution * 0.5)) + 1)
    for i in range(steps + 1):
        t = i / float(steps)
        x = a[0] + (b[0] - a[0]) * t
        y = a[1] + (b[1] - a[1]) * t
        row, col = world_to_cell(occupancy, x, y)
        if not in_bounds(clearance.shape, row, col):
            return False
        if clearance[row, col] < min_clearance:
            return False
    return True


def choose_approach(occupancy, clearance, waypoint, back=0.9,
                    min_clearance=0.16):
    """舱位前 0.9m 的对准点：车先到这里，再让泊车直线进舱。

    从航点沿其朝向反方向退，退到既合规又和航点直线可达的位置；
    都不行就退而求其次（只要合规），最后返回航点本身。
    """
    x, y, yaw = float(waypoint[0]), float(waypoint[1]), float(waypoint[2])
    dx, dy = math.cos(yaw), math.sin(yaw)
    fallback = None
    # 从最远处往回收：找到最远的、既合规又能直线对准舱位的点
    for step in range(int(back / 0.05), -1, -1):
        dist = step * 0.05
        px, py = x - dx * dist, y - dy * dist
        row, col = world_to_cell(occupancy, px, py)
        if (not in_bounds(clearance.shape, row, col)
                or clearance[row, col] < min_clearance):
            continue
        if fallback is None:
            fallback = (px, py)
        if _segment_clear((px, py), (x, y), occupancy, clearance,
                          min_clearance * 0.75):
            return (px, py)
    if fallback is not None:
        return fallback
    return (x, y)


def wrap_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def lookahead_target(path, x, y, lookahead):
    """路径上「车身投影点 + lookahead 米」处的点；超出就取终点。

    先把车投影到每段折线上找最近点（不是最近顶点），再按弧长往前
    取点。平滑后的路径段很长，按顶点取会让预瞄点落在车后方，
    纯跟踪就会绕着预瞄点打转。
    """
    if not path:
        return None
    if len(path) == 1:
        return (path[0][0], path[0][1])

    best_d2 = 1e18
    best_s = 0.0
    total = 0.0
    for a, b in zip(path[:-1], path[1:]):
        ax, ay = a
        dx, dy = b[0] - ax, b[1] - ay
        seg = math.hypot(dx, dy)
        if seg <= 1e-9:
            continue
        t = ((x - ax) * dx + (y - ay) * dy) / (seg * seg)
        t = max(0.0, min(1.0, t))
        qx, qy = ax + dx * t, ay + dy * t
        d2 = (qx - x) ** 2 + (qy - y) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_s = total + seg * t
        total += seg

    target_s = best_s + max(float(lookahead), 0.0)
    if target_s >= total:
        return (path[-1][0], path[-1][1])

    acc = 0.0
    for a, b in zip(path[:-1], path[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg <= 1e-9:
            continue
        if acc + seg >= target_s:
            ratio = (target_s - acc) / seg
            return (a[0] + (b[0] - a[0]) * ratio,
                    a[1] + (b[1] - a[1]) * ratio)
        acc += seg
    return (path[-1][0], path[-1][1])
