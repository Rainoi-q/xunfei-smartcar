"""生成绕锥区的 nav2 参数副本（降低 MPPI 巡航速度）。

用法（车上）：
    python3 tools/make_cone_nav2_params.py \
        /home/wheeltec/wheeltec_ros2/install/wheeltec_nav2/share/wheeltec_nav2/param/wheeltec_params/param_mini_mec.yaml \
        /tmp/nav2_cone.yaml --vx-max 0.3

生成的副本保留原文件全部注释，只替换 FollowPath 下的 vx_max/vx_min
（以及可选的 vy_max）。启动 nav2 时用 params_file:=/tmp/nav2_cone.yaml
覆盖原参数；跑完锥区想恢复原速就重新用原参数文件启动。
"""
import argparse
import re
import sys

import yaml


def replace_param(text, name, value):
    """按行替换 `name: 数字`，保留缩进和行尾注释。"""
    pattern = re.compile(
        r'^(\s*%s\s*:\s*)([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)'
        r'(\s*(?:#.*)?)$' % re.escape(name), re.MULTILINE)
    new_text, count = pattern.subn(
        lambda m: '%s%.3g%s' % (m.group(1), value, m.group(3)), text)
    return new_text, count


def main():
    parser = argparse.ArgumentParser(description='生成绕锥区 nav2 参数副本')
    parser.add_argument('src', help='原 nav2 参数 yaml')
    parser.add_argument('dst', help='输出 yaml（可写 /tmp/nav2_cone.yaml）')
    parser.add_argument('--vx-max', type=float, default=0.30,
                        help='前进限速 m/s（默认 0.30）')
    parser.add_argument('--vx-min', type=float, default=-0.30,
                        help='倒车限速 m/s（默认 -0.30）')
    parser.add_argument('--vy-max', type=float, default=None,
                        help='横移限速 m/s（默认不改）')
    args = parser.parse_args()

    with open(args.src, encoding='utf-8', newline='') as f:
        text = f.read()

    text, n_vx = replace_param(text, 'vx_max', args.vx_max)
    text, n_vxmin = replace_param(text, 'vx_min', args.vx_min)
    if n_vx != 1 or n_vxmin != 1:
        sys.exit('vx_max/vx_min 出现次数异常（%d/%d），请检查参数文件'
                 % (n_vx, n_vxmin))

    if args.vy_max is not None:
        text, n_vy = replace_param(text, 'vy_max', args.vy_max)
        if n_vy != 1:
            sys.exit('vy_max 出现次数异常（%d）' % n_vy)

    with open(args.dst, 'w', encoding='utf-8', newline='') as f:
        f.write(text)

    # 用 yaml 再解析一遍，确认改完仍是合法参数文件
    with open(args.dst, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    params = (cfg.get('controller_server', {})
                 .get('ros__parameters', {}).get('FollowPath', {}))
    got_vx = params.get('vx_max')
    got_vxmin = params.get('vx_min')
    if (got_vx is None or abs(got_vx - args.vx_max) > 1e-6
            or got_vxmin is None or abs(got_vxmin - args.vx_min) > 1e-6):
        sys.exit('写入后校验失败：vx_max=%s vx_min=%s' % (got_vx, got_vxmin))

    print('已写入 %s' % args.dst)
    print('FollowPath: vx_max=%.2f vx_min=%.2f%s' % (
        got_vx, got_vxmin,
        ' vy_max=%.2f' % params['vy_max'] if args.vy_max is not None else ''))


if __name__ == '__main__':
    main()
