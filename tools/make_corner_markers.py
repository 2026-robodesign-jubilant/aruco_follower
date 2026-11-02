#!/usr/bin/env python3
"""四隅にArUcoマーカを配置した小さい紙のPDFを作る.

A4を横に半分（A5横 210x148.5mm）にして使う想定。PDFはA4で、上半分が
紙面、下半分に印刷倍率を確認するための定規と諸元が入る。

紙面は右側を上として使う。IDの文字はそれに合わせて回転させ、マーカの
外側（紙の縁との間）に置く。クワイエットゾーンには何も描かない。

マーカはモジュールごとのベクタ矩形で描くので、印刷解像度に依存せず滲まない。

使い方:
    python3 tools/make_corner_markers.py
    python3 tools/make_corner_markers.py --ids 0 1 2 3 --marker-mm 25
"""

import argparse
import datetime
import math

import cv2

import numpy as np

from reportlab.lib.colors import black, white
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.pdfgen import canvas

# aruco_opencv の既定と同じ辞書
DICT_NAME = '4X4_50'
DICT_ID = cv2.aruco.DICT_4X4_50

# A4(210x297)を横に半分にした紙
PAPER_W, PAPER_H = 210.0, 148.5

# D435 カラーの公称視野
FOV_H, FOV_V = 69.4, 42.5


def marker_bits(marker_id):
    """マーカを6x6のモジュール行列（Trueが黒）で返す."""
    dictionary = (cv2.aruco.Dictionary_get(DICT_ID)
                  if hasattr(cv2.aruco, 'Dictionary_get')
                  else cv2.aruco.getPredefinedDictionary(DICT_ID))
    draw = (cv2.aruco.drawMarker if hasattr(cv2.aruco, 'drawMarker')
            else cv2.aruco.generateImageMarker)
    # sidePixels=6 で 1モジュール=1画素になる（4ビット + 枠1モジュール）
    return draw(dictionary, marker_id, 6) == 0


def corner_centers(args):
    """紙の左下を原点とした、黒い正方形の中心4点 [mm]."""
    half = args.inset_mm + args.quiet_mm + args.marker_mm / 2.0
    return [
        (half, PAPER_H - half),              # 左上
        (PAPER_W - half, PAPER_H - half),    # 右上
        (PAPER_W - half, half),              # 右下
        (half, half),                        # 左下
    ]


def draw_marker(pdf, bits, cx, cy, side_mm):
    """中心(cx, cy)[mm]に一辺side_mmの黒い正方形としてマーカを描く."""
    step = side_mm / bits.shape[0]
    x0, y0 = cx - side_mm / 2.0, cy - side_mm / 2.0
    pdf.setFillColor(black)
    rows = bits.shape[0]
    for row in range(rows):
        for col in range(bits.shape[1]):
            if not bits[row, col]:
                continue
            # 画像は上から下、PDFは下から上
            pdf.rect((x0 + col * step) * mm,
                     (y0 + (rows - 1 - row) * step) * mm,
                     step * mm, step * mm, stroke=0, fill=1)


def draw_id_label(pdf, marker_id, cx, cy, tile_mm):
    """IDをマーカの外側（紙の縁側）に、紙面の向きに合わせて回転して書く.

    紙面は右側が上なので、読むときは紙を反時計回りに90度回す。
    文字はその分だけ先に時計回りへ倒しておく。
    """
    outward = -1 if cx < PAPER_W / 2 else 1
    x = cx + outward * (tile_mm / 2 + 4.0)
    pdf.saveState()
    pdf.setFillColor(black)
    pdf.setFont('Helvetica', 6)
    pdf.translate(x * mm, cy * mm)
    pdf.rotate(-90)
    pdf.drawCentredString(0, -2, f'id={marker_id}')
    pdf.restoreState()


def clockwise_from_top_left(ids):
    """紙面を使う向き（右が上）で見たときの、左上から時計回りのID順."""
    # 描画順は [左上, 右上, 右下, 左下]。右を上にすると1つずれる
    return [ids[1], ids[2], ids[3], ids[0]]


def working_distance(args):
    """四隅が画角に入る最小距離 [m] を返す（紙の長辺を画像の横に合わせる）."""
    half = args.inset_mm + args.quiet_mm
    ax, ay = PAPER_W / 2.0 - half, PAPER_H / 2.0 - half
    return max(ax / math.tan(math.radians(FOV_H / 2)),
               ay / math.tan(math.radians(FOV_V / 2))) / 1000.0


def build_pdf(args, bits_by_id):
    """A4のPDFを書き出す。上半分が紙面、下半分が確認用."""
    pdf = canvas.Canvas(args.out, pagesize=A4)
    pdf.setTitle(f'ArUco corner markers {args.ids}')

    # --- 上半分: 切り取って使う紙面 ---
    origin_y = PAPER_H  # A4(297)の上半分の下端
    pdf.setStrokeColor(black)
    pdf.setLineWidth(0.3)
    pdf.rect(0, origin_y * mm, PAPER_W * mm, PAPER_H * mm, stroke=1, fill=0)

    for marker_id, (cx, cy) in zip(args.ids, corner_centers(args)):
        # 白の余白（クワイエットゾーン）を明示的に敷く
        tile = args.marker_mm + 2 * args.quiet_mm
        pdf.setFillColor(white)
        pdf.rect((cx - tile / 2) * mm, (origin_y + cy - tile / 2) * mm,
                 tile * mm, tile * mm, stroke=0, fill=1)
        draw_marker(pdf, bits_by_id[marker_id], cx, origin_y + cy,
                    args.marker_mm)
        draw_id_label(pdf, marker_id, cx, origin_y + cy, tile)

    # --- 切り取り線 ---
    pdf.setDash(4, 4)
    pdf.setLineWidth(0.5)
    pdf.line(0, origin_y * mm, PAPER_W * mm, origin_y * mm)
    pdf.setDash()
    pdf.setFont('Helvetica', 7)
    pdf.drawString(4 * mm, (origin_y - 4) * mm, 'cut here')

    # --- 下半分: 印刷倍率の確認と諸元 ---
    y = origin_y - 18
    pdf.setFont('Helvetica-Bold', 9)
    pdf.drawString(10 * mm, y * mm, 'Print scale check')
    y -= 7
    pdf.setFont('Helvetica', 7.5)
    pdf.drawString(10 * mm, y * mm,
                   'Measure the bar below. It must be exactly 100 mm. '
                   'If not, printer scaling is on.')
    y -= 6
    # 100mmの定規。10mm刻みの目盛り
    pdf.setLineWidth(0.5)
    pdf.line(10 * mm, y * mm, 110 * mm, y * mm)
    for i in range(11):
        tick = 3 if i % 5 else 5
        pdf.line((10 + i * 10) * mm, y * mm,
                 (10 + i * 10) * mm, (y - tick) * mm)
    pdf.setFont('Helvetica', 6)
    for i in (0, 5, 10):
        pdf.drawCentredString((10 + i * 10) * mm, (y - 9) * mm,
                              f'{i * 10}')

    y -= 18
    pdf.setFont('Helvetica-Bold', 9)
    pdf.drawString(10 * mm, y * mm, 'Specification')
    pdf.setFont('Helvetica', 7.5)
    distance = working_distance(args)
    lines = [
        f'dictionary        : {DICT_NAME}',
        'paper orientation : the RIGHT edge of this sheet is the TOP',
        f'marker ids        : '
        f'{", ".join(str(i) for i in clockwise_from_top_left(args.ids))}'
        '  (clockwise from top-left, in that orientation)',
        f'black square side : {args.marker_mm:.1f} mm'
        '   <- use this for the marker_size parameter',
        f'quiet zone        : {args.quiet_mm:.1f} mm (white, all four sides)',
        f'paper             : {PAPER_W:.0f} x {PAPER_H:.1f} mm (A4 halved)',
        f'marker inset      : {args.inset_mm:.1f} mm from paper edge',
        f'min camera dist.  : {distance:.3f} m'
        f'  (recommend {distance * 1.2:.2f} m or more)',
        'camera fov assumed: '
        f'{FOV_H:.1f} x {FOV_V:.1f} deg (D435 color, nominal)',
        f'generated         : {datetime.date.today().isoformat()}',
    ]
    for line in lines:
        y -= 5.2
        pdf.drawString(10 * mm, y * mm, line)

    y -= 9
    pdf.setFont('Helvetica-Oblique', 7)
    pdf.drawString(10 * mm, y * mm,
                   'Camera framing (independent of the reading orientation '
                   'above): let the 210 mm side of the')
    y -= 4.6
    pdf.drawString(10 * mm, y * mm,
                   'paper run across the WIDE axis of the image. '
                   'Across the narrow axis it needs 0.28 m instead.')

    pdf.showPage()
    pdf.save()


def verify(args, bits_by_id, dpi=300):
    """同じ寸法でPNGに起こし、検出できるか・位置が合うかを確かめる."""
    scale = dpi / 25.4
    width = int(round(PAPER_W * scale))
    height = int(round(PAPER_H * scale))
    image = np.full((height, width), 255, np.uint8)

    for marker_id, (cx, cy) in zip(args.ids, corner_centers(args)):
        bits = bits_by_id[marker_id]
        side_px = int(round(args.marker_mm * scale))
        tile = cv2.resize(np.where(bits, 0, 255).astype(np.uint8),
                          (side_px, side_px),
                          interpolation=cv2.INTER_NEAREST)
        # PNGは上原点、設計は下原点
        left = int(round((cx - args.marker_mm / 2) * scale))
        top = int(round((PAPER_H - cy - args.marker_mm / 2) * scale))
        image[top:top + side_px, left:left + side_px] = tile

    dictionary = (cv2.aruco.Dictionary_get(DICT_ID)
                  if hasattr(cv2.aruco, 'Dictionary_get')
                  else cv2.aruco.getPredefinedDictionary(DICT_ID))
    params = (cv2.aruco.DetectorParameters_create()
              if hasattr(cv2.aruco, 'DetectorParameters_create')
              else cv2.aruco.DetectorParameters())
    found, ids, _ = cv2.aruco.detectMarkers(image, dictionary,
                                            parameters=params)

    print(f'検証: {dpi} dpi に起こして検出')
    if ids is None:
        print('  検出できなかった')
        return False

    detected = {}
    for quad, marker_id in zip(found, ids.flatten()):
        centre = quad.reshape(4, 2).mean(axis=0)
        detected[int(marker_id)] = (centre[0] / scale,
                                    PAPER_H - centre[1] / scale)

    ok = True
    for marker_id, (cx, cy) in zip(args.ids, corner_centers(args)):
        if marker_id not in detected:
            print(f'  id={marker_id}: 検出できなかった')
            ok = False
            continue
        dx = detected[marker_id][0] - cx
        dy = detected[marker_id][1] - cy
        error = math.hypot(dx, dy)
        mark = 'OK' if error < 0.3 else '位置がずれている'
        print(f'  id={marker_id}: 設計 ({cx:6.2f}, {cy:6.2f}) mm  '
              f'検出 ({detected[marker_id][0]:6.2f}, '
              f'{detected[marker_id][1]:6.2f}) mm  '
              f'誤差 {error:.3f} mm  {mark}')
        ok = ok and error < 0.3

    extra = set(detected) - set(args.ids)
    if extra:
        print(f'  余分に検出された: {sorted(extra)}')
        ok = False
    return ok


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ids', type=int, nargs=4, default=[1, 2, 3, 4],
                        help='左上から時計回りのマーカID（既定 1 2 3 4）')
    parser.add_argument('--marker-mm', type=float, default=30.0,
                        help='黒い正方形の一辺 [mm]')
    parser.add_argument('--quiet-mm', type=float, default=7.5,
                        help='マーカ周囲の白余白 [mm]。1モジュール以上必要')
    parser.add_argument('--inset-mm', type=float, default=8.0,
                        help='紙の端から白余白の外側まで [mm]')
    parser.add_argument('--out', default='aruco_marker/corner0/corner0.pdf')
    args = parser.parse_args()

    if len(set(args.ids)) != 4:
        parser.error('IDが重複している')
    module_mm = args.marker_mm / 6.0
    if args.quiet_mm < module_mm:
        parser.error(f'quiet-mm は1モジュール({module_mm:.2f}mm)以上必要')

    bits_by_id = {i: marker_bits(i) for i in args.ids}
    build_pdf(args, bits_by_id)
    print(f'書き出した: {args.out}')
    print(f'  辞書 {DICT_NAME} / ID {args.ids} / 黒 {args.marker_mm}mm / '
          f'白余白 {args.quiet_mm}mm')
    print(f'  四隅が画角に入る最小距離 {working_distance(args):.3f} m')
    print()
    if not verify(args, bits_by_id):
        raise SystemExit('検証に失敗した')
    print('検証を通過')


if __name__ == '__main__':
    main()
