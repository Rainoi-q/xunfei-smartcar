"""纯逻辑：过滤雷达近距离（可选远距离）回波。

车体、轮子、贴墙的近距离回波会被 nav2 的 obstacle layer 当成障碍。
起点旁边的墙只有 0.2~0.3 m 时，这些回波经膨胀后会把车自己圈死，
NavFn 认为起点被围住，任何目标都规划失败（实测可通行区域只剩 45 格）。

把这些近距点改成 inf，costmap 就会忽略；原始 /scan 不动，
避障（obstacle_avoider）和 AMCL 仍用原始数据。
"""

import math


def filter_ranges(ranges, min_range, max_range=None):
    """返回新列表：小于 min_range 或大于 max_range 的量程改成 inf。

    NaN 也转成 inf（costmap 只认 inf 为无效值）；inf 保持不变。
    max_range 为 None 或 0 时不限远距离。
    """
    low = float(min_range)
    high = float(max_range) if max_range else None
    out = []
    for value in ranges:
        r = float(value)
        if math.isnan(r) or r < low or (high is not None and r > high):
            out.append(math.inf)
        else:
            out.append(r)
    return out
