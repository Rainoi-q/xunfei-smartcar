"""重新生成仿真用的二维码位图（本地运行，不需要 ROS）。

生成两组资产写入 src/simulation/virtual_sim/virtual_sim/qr_asset.py：
    legacy                      旧 JSON 码（destination=door_3）
    url_food / url_daily / url_electronics
                                URL 码（http://192.168.0.100:3000/api/<key>）
    park                        车间泊车码（{"park":true}，无 destination，
                                下单/订单节点都会忽略，只给泊车节点找车位）
矩阵不带静区（边框由 World 贴图时留白）。

URL 码里的 IP 固定为 192.168.0.100（车上自跑物品查询服务的地址）。
换地址改 URL_BASE 后重新运行本脚本。

用法：
    python tools/gen_qr_asset.py
    python tools/gen_qr_asset.py --ecc M --preview out/qr_preview.png
"""

import argparse
import os
import sys

try:
    import qrcode
    from qrcode.constants import (ERROR_CORRECT_H, ERROR_CORRECT_L,
                                  ERROR_CORRECT_M, ERROR_CORRECT_Q)
except ImportError:
    sys.exit('缺少 qrcode：python -m pip install --user qrcode')

ECCS = {
    'L': ERROR_CORRECT_L,
    'M': ERROR_CORRECT_M,
    'Q': ERROR_CORRECT_Q,
    'H': ERROR_CORRECT_H,
}

PAYLOAD = ('{"order_id":"A03","consignee":"zhang_san",'
           '"destination":"door_3","priority":2,"weight_kg":1.5}')

# 车上 qr_item_server 的地址（sim.launch.py 的 qr_server_port 默认 3000）
URL_BASE = 'http://192.168.0.100:3000'
URL_CATEGORIES = ('food', 'daily', 'electronics')

# 车间泊车码：故意不写 destination，避免被 mission_manager 当成新订单
PARK_PAYLOAD = '{"park":true}'

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TARGET = os.path.join(ROOT, 'src', 'simulation', 'virtual_sim',
                      'virtual_sim', 'qr_asset.py')


def build_matrix(payload, ecc='L'):
    qr = qrcode.QRCode(error_correction=ECCS[ecc], box_size=1, border=0)
    qr.add_data(payload)
    qr.make(fit=True)
    return qr.get_matrix(), qr.version


def _rows(matrix):
    return [''.join('1' if cell else '0' for cell in row) for row in matrix]


def write_asset(assets, ecc):
    """assets: [(name, payload, matrix, version)]，第一项同时作为 legacy 兼容名。"""
    first_name, first_payload, first_matrix, first_version = assets[0]
    lines = [
        '"""仿真与演示用二维码位图（离线生成，避免车上再装 qrcode 库）。',
        '',
        'QR_MATRIX / QR_PAYLOAD 是旧 JSON 码（destination=door_3）；',
        'QR_ASSETS 供 sim.launch.py 的 qr_asset 参数选择：',
        '    legacy / url_food / url_daily / url_electronics / park',
        'URL 码指向车上物品查询服务 %s/api/<key>。' % URL_BASE,
        '需要打印实物时运行 tools/make_qr_samples.py。',
        '由 tools/gen_qr_asset.py 生成，不要手改。',
        '"""',
        '',
        'QR_PAYLOAD = %r' % first_payload,
        '',
        '# version %d, ECC %s, %d x %d 模块（不含静区）' % (
            first_version, ecc, len(first_matrix), len(first_matrix)),
        'QR_MATRIX = [',
    ]
    for row in _rows(first_matrix):
        lines.append('    %r,' % row)
    lines.append(']')
    lines.append('')

    lines.append('URL_BASE = %r' % URL_BASE)
    lines.append('')
    lines.append('QR_PAYLOADS = {')
    for name, payload, _matrix, _version in assets:
        lines.append('    %r: %r,' % (name, payload))
    lines.append('}')
    lines.append('')
    lines.append('# 名称 -> 矩阵（行字符串，1=黑）')
    lines.append('QR_ASSETS = {')
    for name, _payload, matrix, _version in assets:
        lines.append('    %r: [' % name)
        for row in _rows(matrix):
            lines.append('        %r,' % row)
        lines.append('    ],')
    lines.append('}')
    lines.append('')
    with open(TARGET, 'w', encoding='utf-8', newline='\n') as handle:
        handle.write('\n'.join(lines))
    return TARGET


def write_preview(matrix, path):
    from PIL import Image
    scale = 8
    border = 4
    n = len(matrix)
    side = (n + border * 2) * scale
    image = Image.new('L', (side, side), 255)
    pixels = image.load()
    for row, line in enumerate(matrix):
        for col, cell in enumerate(line):
            if not cell:
                continue
            x0 = (col + border) * scale
            y0 = (row + border) * scale
            for y in range(y0, y0 + scale):
                for x in range(x0, x0 + scale):
                    pixels[x, y] = 0
    directory = os.path.dirname(path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    image.save(path)
    return path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--ecc', default='L', choices=sorted(ECCS))
    parser.add_argument('--payload', default=None,
                        help='只覆盖 legacy 码内容（默认固定 JSON）')
    parser.add_argument('--preview', default='')
    args = parser.parse_args()

    legacy_payload = args.payload if args.payload else PAYLOAD
    assets = []
    for name, payload in ([('legacy', legacy_payload)] + [
            ('url_' + key, '%s/api/%s' % (URL_BASE, key))
            for key in URL_CATEGORIES] + [('park', PARK_PAYLOAD)]):
        matrix, version = build_matrix(payload, args.ecc)
        assets.append((name, payload, matrix, version))
        print('%-16s version %d  %dx%d' % (
            name, version, len(matrix), len(matrix)))

    print('写入', write_asset(assets, args.ecc))
    if args.preview:
        print('预览(legacy)', write_preview(assets[0][2], args.preview))


if __name__ == '__main__':
    main()
