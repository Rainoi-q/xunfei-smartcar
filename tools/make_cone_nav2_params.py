"""生成 nav2 参数副本（绕锥降速 / 过滤近距雷达 / 预设 AMCL 起点）。

用法（车上）：
    python3 tools/make_cone_nav2_params.py \
        /home/wheeltec/wheeltec_ros2/install/wheeltec_nav2/share/wheeltec_nav2/param/wheeltec_params/param_mini_mec.yaml \
        /tmp/nav2_field.yaml --vx-max 0.3 \
        --scan-topic /scan_filtered \
        --global-obstacle-layer off \
        --initial-pose -0.777 -2.187 -170.1

生成的副本保留原文件全部注释，只替换：
  * FollowPath 下的 vx_max/vx_min（以及可选的 vy_max）——绕锥降速；
  * 局部/全局 costmap 的 scan.topic —— 改订 scan_filter 过滤后的雷达；
  * 全局 costmap 的 obstacle_layer 开关 —— 起点贴墙时障碍层+膨胀会把
    车圈死（实测起点可通行区域只剩 45 格，规划全部失败；关掉后恢复到
    7088 格，所有航点规划成功）。全局规划只用静态地图，移动障碍（雪糕筒）
    交给局部 costmap + MPPI 绕；
  * 局部/全局 costmap 的 obstacle_min_range —— 额外保险（当前 nav2
    版本对近距离回波过滤不彻底，不能只靠它）；
  * amcl 的 initial_pose.x/y/yaw（度）—— 车每次都停在起点，开机即定位，
    避免 AMCL 先在 (0,0,0) 积累错误的 costmap 障碍。
启动 nav2 时用 params_file:=/tmp/nav2_field.yaml 覆盖原参数。
"""
import argparse
import math
import re
import sys

import yaml

ENCODINGS = ('utf-8', 'gbk')


def read_text(path):
    """原文件注释是 GBK，优先 UTF-8，失败再按 GBK 读。"""
    raw = open(path, 'rb').read()
    for enc in ENCODINGS:
        try:
            return raw.decode(enc), enc
        except UnicodeDecodeError:
            continue
    sys.exit('无法解码参数文件（尝试过 %s）' % '/'.join(ENCODINGS))


def replace_param(text, name, value, fmt='%.3g', expect=1):
    """按行替换 `name: 数字`，保留缩进和行尾注释。"""
    pattern = re.compile(
        r'^(\s*%s\s*:\s*)([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)'
        r'(\s*(?:#.*)?)$' % re.escape(name), re.MULTILINE)

    def repl(m):
        return m.group(1) + (fmt % value) + m.group(3)

    new_text, count = pattern.subn(repl, text)
    if expect is not None and count != expect:
        sys.exit('%s 出现次数异常（%d，期望 %d），请检查参数文件'
                 % (name, count, expect))
    return new_text, count


def replace_topic(text, value, expect=2):
    """替换 costmap 观测源的 `topic: /scan`（不动 amcl 的 scan_topic）。"""
    pattern = re.compile(
        r'^(\s*topic\s*:\s*)([^\s#]+)(\s*(?:#.*)?)$', re.MULTILINE)
    new_text, count = pattern.subn(
        lambda m: m.group(1) + value + m.group(3), text)
    if count != expect:
        sys.exit('costmap topic 出现次数异常（%d，期望 %d），请检查参数文件'
                 % (count, expect))
    return new_text


def set_global_obstacle_layer(text, enabled):
    """开关全局 costmap 的 obstacle_layer（只匹配 ObstacleLayer 那一段）。"""
    pattern = re.compile(
        r'(obstacle_layer:[^\n]*\n\s*plugin:\s*"nav2_costmap_2d::ObstacleLayer"'
        r'[^\n]*\n\s*enabled:\s*)(?:True|False)')

    def repl(m):
        return m.group(1) + ('True' if enabled else 'False')

    new_text, count = pattern.subn(repl, text)
    if count != 1:
        sys.exit('全局 obstacle_layer.enabled 出现次数异常（%d），请检查参数文件'
                 % count)
    return new_text


def nested(cfg, path):
    cur = cfg
    for key in path:
        if not isinstance(cur, dict) or key not in cur:
            return None
        cur = cur[key]
    return cur


def main():
    parser = argparse.ArgumentParser(description='生成场地 nav2 参数副本')
    parser.add_argument('src', help='原 nav2 参数 yaml')
    parser.add_argument('dst', help='输出 yaml（可写 /tmp/nav2_field.yaml）')
    parser.add_argument('--vx-max', type=float, default=0.30,
                        help='前进限速 m/s（默认 0.30）')
    parser.add_argument('--vx-min', type=float, default=-0.30,
                        help='倒车限速 m/s（默认 -0.30）')
    parser.add_argument('--vy-max', type=float, default=None,
                        help='横移限速 m/s（默认不改）')
    parser.add_argument('--obstacle-min-range', type=float, default=None,
                        help='costmap 障碍最小距离 m（建议 0.45，滤掉车体回波）')
    parser.add_argument('--scan-topic', default=None,
                        help='costmap 雷达话题（建议 /scan_filtered），默认不改')
    parser.add_argument('--global-obstacle-layer', choices=('on', 'off'),
                        default=None,
                        help='全局 costmap 障碍层开关（off=只用静态地图规划）')
    parser.add_argument('--initial-pose', nargs=3, type=float,
                        metavar=('X', 'Y', 'YAW_DEG'),
                        help='AMCL 起点位姿（x y yaw度），默认不改')
    args = parser.parse_args()

    text, enc = read_text(args.src)

    text, _ = replace_param(text, 'vx_max', args.vx_max)
    text, _ = replace_param(text, 'vx_min', args.vx_min)
    if args.vy_max is not None:
        text, _ = replace_param(text, 'vy_max', args.vy_max)

    if args.scan_topic is not None:
        text = replace_topic(text, args.scan_topic)

    if args.global_obstacle_layer is not None:
        text = set_global_obstacle_layer(
            text, args.global_obstacle_layer == 'on')

    if args.obstacle_min_range is not None:
        # 局部 voxel_layer + 全局 obstacle_layer 各一处
        text, _ = replace_param(text, 'obstacle_min_range',
                                args.obstacle_min_range, expect=2)

    pose = None
    if args.initial_pose is not None:
        x, y, yaw_deg = args.initial_pose
        pose = (x, y, math.radians(yaw_deg))
        for name, value in (('initial_pose.x', pose[0]),
                            ('initial_pose.y', pose[1]),
                            ('initial_pose.yaw', pose[2])):
            text, _ = replace_param(text, name, value, fmt='%.6g')

    with open(args.dst, 'w', encoding=enc, newline='') as f:
        f.write(text)

    # 用 yaml 再解析一遍，确认改完仍是合法参数文件、值确实写进去了
    with open(args.dst, encoding=enc) as f:
        cfg = yaml.safe_load(f)
    params = (cfg.get('controller_server', {})
                 .get('ros__parameters', {}).get('FollowPath', {}))
    got_vx = params.get('vx_max')
    got_vxmin = params.get('vx_min')
    if (got_vx is None or abs(got_vx - args.vx_max) > 1e-6
            or got_vxmin is None or abs(got_vxmin - args.vx_min) > 1e-6):
        sys.exit('写入后校验失败：vx_max=%s vx_min=%s' % (got_vx, got_vxmin))

    costmap_sources = [
        ('local', ['local_costmap', 'local_costmap', 'ros__parameters',
                   'voxel_layer', 'scan']),
        ('global', ['global_costmap', 'global_costmap', 'ros__parameters',
                    'obstacle_layer', 'scan']),
    ]

    if args.scan_topic is not None:
        for label, path in costmap_sources:
            got = nested(cfg, path + ['topic'])
            if got != args.scan_topic:
                sys.exit('%s costmap scan.topic 校验失败：%s' % (label, got))

    if args.global_obstacle_layer is not None:
        got = nested(cfg, ['global_costmap', 'global_costmap',
                           'ros__parameters', 'obstacle_layer', 'enabled'])
        want = args.global_obstacle_layer == 'on'
        if got is not want:
            sys.exit('全局 obstacle_layer.enabled 校验失败：%s' % got)

    if args.obstacle_min_range is not None:
        for label, path in costmap_sources:
            got = nested(cfg, path + ['obstacle_min_range'])
            if got is None or abs(got - args.obstacle_min_range) > 1e-6:
                sys.exit('%s costmap obstacle_min_range 校验失败：%s'
                         % (label, got))

    if pose is not None:
        amcl = cfg.get('amcl', {}).get('ros__parameters', {})
        # 写回文本用 %.6g，往返有约 1e-5 的舍入误差
        for key, want in (('initial_pose.x', pose[0]),
                          ('initial_pose.y', pose[1]),
                          ('initial_pose.yaw', pose[2])):
            got = amcl.get(key)
            if got is None or abs(got - want) > 1e-4:
                sys.exit('AMCL %s 校验失败：%s' % (key, got))
        if not amcl.get('set_initial_pose'):
            sys.exit('AMCL set_initial_pose 不是 True，初始位姿不会生效')

    print('已写入 %s（编码 %s）' % (args.dst, enc))
    print('FollowPath: vx_max=%.2f vx_min=%.2f%s' % (
        got_vx, got_vxmin,
        ' vy_max=%.2f' % params['vy_max'] if args.vy_max is not None else ''))
    if args.scan_topic is not None:
        print('costmap scan.topic=%s' % args.scan_topic)
    if args.global_obstacle_layer is not None:
        print('global obstacle_layer.enabled=%s'
              % (args.global_obstacle_layer == 'on'))
    if args.obstacle_min_range is not None:
        print('costmap obstacle_min_range=%.2f m' % args.obstacle_min_range)
    if pose is not None:
        print('AMCL initial_pose: x=%.3f y=%.3f yaw=%.3f rad (%.1f deg)'
              % (pose[0], pose[1], pose[2],
                 math.degrees(pose[2])))


if __name__ == '__main__':
    main()
