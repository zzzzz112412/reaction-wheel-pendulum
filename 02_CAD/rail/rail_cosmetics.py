"""导轨外观件（第 2 轮，2026-12-15）：让导轨这一半和 V4 摆、电子舱用同一套造型语言。

  电机罩          罩住裸露的 42 步进（灰色铁块是整机里最“不像产品”的东西）：45° 竖向切面 + 顶面三角纹，
                  内壁 4 条压配筋直接卡在电机机身上，不用螺丝
  刻度尺 ×2 段    贴在 2040 前面（观众那一面），−150…+150 mm 刻度，±140 软限位三角标，±155 以外斜纹警示区；
                  背面有定位键插进 2040 前槽，保证是直的。分两段是为了光固化打印机放得下（每段 170 mm）
  小车转接板 v2   = v1 + 前沿一片指针，指着刻度尺读小车位置（其余尺寸和 v1 完全一样）

坐标和尺寸全部沿用 rail_v1.py（V3 全局坐标）。运行：python rail_cosmetics.py → STL/ 里的 *_v2.stl
"""
import math
import os

import cadquery as cq

import rail_v1 as R
from rail_v1 import box, cyl_y

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------- 电机罩
M_HALF = 21.15          # 42.3 / 2：NEMA17 机身 42.3 方
GAP = 0.25              # 内壁到机身的间隙
RIB = 0.4               # 压配筋凸出（筋处过盈 0.15）
WALL, TOP = 2.0, 2.5
MOTOR_TOP_Y = -10.0     # 40 mm 机身：安装面 Y −50 → 后端盖 Y −10
FACET = 4.5             # 竖边 45° 切面，和电子舱一致
CABLE_W = 14.0          # 背面（−Z，朝电控盒）出线槽


def _octo_prism(x0, x1, z0, z1, c, y0, y1):
    """XZ 截面是切角矩形（八边形），沿 Y 从 y0 拉到 y1。"""
    pts = [(x0 + c, z0), (x1 - c, z0), (x1, z0 + c), (x1, z1 - c), (x1 - c, z1), (x0 + c, z1), (x0, z1 - c), (x0, z0 + c)]
    return cq.Workplane("XZ", origin=(0, y1, 0)).polyline([(x, z) for x, z in pts]).close().extrude(y1 - y0)


def motor_hood():
    cx, cz = R.MOTOR_X, R.PULLEY_Z
    hi = M_HALF + GAP
    ho = hi + WALL
    y0, y_in, y1 = R.MOTOR_FACE_Y, MOTOR_TOP_Y + 1.5, MOTOR_TOP_Y + 1.5 + TOP
    outer = _octo_prism(cx - ho, cx + ho, cz - ho, cz + ho, FACET, y0, y1)
    inner = _octo_prism(cx - hi, cx + hi, cz - hi, cz + hi, FACET - WALL * (math.sqrt(2) - 1), y0 - 1, y_in)
    h = outer.cut(inner)
    try:
        h = h.faces(">Y").edges().chamfer(1.6)
    except Exception:
        pass
    # 压配筋：四面中间各一条竖筋
    for (dx, dz, sx, sz) in ((hi - RIB, 0, RIB, 4), (-hi, 0, RIB, 4), (0, hi - RIB, 4, RIB), (0, -hi, 4, RIB)):
        x0 = cx + dx if sx == RIB else cx - sx / 2
        z0 = cz + dz if sz == RIB else cz - sz / 2
        h = h.union(box((x0, x0 + sx), (y0 + 3, y_in - 3), (z0, z0 + sz)))
    # 背面出线槽（从下沿往上，开口朝下）
    h = h.cut(box((cx - CABLE_W / 2, cx + CABLE_W / 2), (y0 - 1, y_in - 8), (cz - ho - 1, cz - hi + 0.5)))
    # 顶面三角纹（盲孔 0.8 深），和飞轮/轴承座的三角镂空同一套比例
    side, pitch, row = 4.6, 7.5, 6.5
    hgt = side * math.sqrt(3) / 2
    tris = None
    for j in range(-2, 3):
        for i in range(-3, 4):
            up = (i + j) % 2 == 0
            tx = cx + i * pitch / 2
            tz = cz + j * row
            if abs(tx - cx) > hi - 6 or abs(tz - cz) > hi - 6:
                continue
            s = 1 if up else -1
            pts = [(tx - side / 2, tz - s * hgt / 3), (tx + side / 2, tz - s * hgt / 3), (tx, tz + s * 2 * hgt / 3)]
            t = cq.Workplane("XZ", origin=(0, y1 + 0.01, 0)).polyline([(x, z) for x, z in pts]).close().extrude(0.81)
            tris = t if tris is None else tris.union(t)
    if tris is not None:
        h = h.cut(tris)
    # 正面（+Z，观众那一面）五道横向装饰槽，和电子舱线仓顶上的槽一样
    for k in range(5):
        y = y1 - 9 - k * 5.0
        h = h.cut(box((cx - ho + FACET + 1.5, cx + ho - FACET - 1.5), (y - 0.5, y + 0.5), (cz + ho - 0.6, cz + ho + 1)))
    return h


# ---------------------------------------------------------------- 刻度尺
S_Y = (R.BASE_Y[0] + 1.0, R.BASE_Y[1] - 1.0)      # −81 … −63（2040 前面 20 高，上下各留 1）
S_Z0, S_T = R.BASE_Z[1], 2.0                        # 贴在 Z −32 前面，厚 2
KEY_W, KEY_D = 5.6, 1.8                             # 定位键插进前槽（槽口 6.2）
CENTRE_X = R.CAR_X0                                 # 小车中心 x = 0 时的全局 X
SPAN = 170.0                                        # ±170（含警示区）
ENG = 0.5                                           # 刻线深度


def _txt(s, x, y, h=2.6):
    pl = cq.Plane(origin=(x, y, S_Z0 + S_T - ENG), xDir=(1, 0, 0), normal=(0, 0, 1))
    return cq.Workplane(pl).text(s, h, ENG + 0.2, font="DejaVu Sans", kind="bold", halign="center", valign="center")


def scale_strip(half):
    """half = -1：−170…0（−X 段）；+1：0…+170（+X 段）。两段在 0 处对接。"""
    xa, xb = (CENTRE_X - SPAN, CENTRE_X) if half < 0 else (CENTRE_X, CENTRE_X + SPAN)
    s = box((xa, xb), S_Y, (S_Z0, S_Z0 + S_T))
    s = s.union(box((xa + 2, xb - 2), (R.REAR_SLOT_Y - KEY_W / 2, R.REAR_SLOT_Y + KEY_W / 2), (S_Z0 - KEY_D, S_Z0 + 0.01)))
    try:
        s = s.faces(">Z").edges().chamfer(0.6)
    except Exception:
        pass
    ytop = S_Y[1]
    cuts = []
    for t in range(-150, 151, 10):
        x = CENTRE_X + t
        if not (xa - 0.01 <= x <= xb + 0.01) or (t == 0 and half > 0):
            continue
        if t == 0:
            continue
        L = 6.0 if t % 50 == 0 else 3.0
        w = 0.6 if t % 50 == 0 else 0.4
        cuts.append(box((x - w / 2, x + w / 2), (ytop - L, ytop + 1), (S_Z0 + S_T - ENG, S_Z0 + S_T + 1)))
        if t % 50 == 0:
            cuts.append(_txt(("−" if t < 0 else "+") + str(abs(t)), x, ytop - 9.5))
    # 0：菱形中心标（两段各刻一半）
    d = cq.Workplane("XY", origin=(0, 0, S_Z0 + S_T - ENG)).polyline(
        [(CENTRE_X, ytop + 0.5), (CENTRE_X + 3, ytop - 3.5), (CENTRE_X, ytop - 7.5), (CENTRE_X - 3, ytop - 3.5)]).close().extrude(ENG + 1)
    cuts.append(d)
    # ±140 软限位：小三角
    for t in (-140, 140):
        x = CENTRE_X + t
        if xa <= x <= xb:
            cuts.append(cq.Workplane("XY", origin=(0, 0, S_Z0 + S_T - ENG)).polyline(
                [(x - 2.2, S_Y[0] + 1.0), (x + 2.2, S_Y[0] + 1.0), (x, S_Y[0] + 4.8)]).close().extrude(ENG + 1))
    # ±155 以外：斜纹警示区
    for sgn in (-1, 1):
        x0 = CENTRE_X + sgn * 155
        if not (xa <= x0 <= xb):
            continue
        for k in range(0, 8):
            xs = x0 + sgn * (1.5 + k * 2.0)
            band = cq.Workplane("XY", origin=(0, 0, S_Z0 + S_T - ENG)).polyline(
                [(xs, S_Y[0] + 1), (xs + 0.7, S_Y[0] + 1), (xs + 0.7 + 6, S_Y[1] - 1), (xs + 6, S_Y[1] - 1)]).close().extrude(ENG + 1)
            cuts.append(band.intersect(box((min(x0, x0 + sgn * 15), max(x0, x0 + sgn * 15)), S_Y, (S_Z0, S_Z0 + S_T + 2))))
    for c in cuts:
        s = s.cut(c)
    # 背面 3 × 双面胶浅槽不做：直接 3M VHB 贴满背面即可
    return s


# ---------------------------------------------------------------- 小车转接板 v2（加指针）
def carriage_plate_v2():
    p = R.carriage_plate()
    x = CENTRE_X
    zf0, zf1 = S_Z0 + S_T + 0.5, R.PL_Z[1] + 0.5   # 指针片在刻度尺前面 0.5 mm，Z −29.5 … −27.5
    tip = S_Y[1] + 1.5                             # 指针尖离刻度尺上沿 1.5 mm
    fin = cq.Workplane("XY", origin=(0, 0, zf0)).polyline(
        [(x - 5, R.PL_Y[1]), (x + 5, R.PL_Y[1]), (x + 5, R.PL_Y[0] - 4), (x, tip), (x - 5, R.PL_Y[0] - 4)]).close().extrude(zf1 - zf0)
    return p.union(fin)


PARTS = {
    "电机罩": motor_hood,
    "刻度尺_-X": lambda: scale_strip(-1),
    "刻度尺_+X": lambda: scale_strip(+1),
    "小车转接板": carriage_plate_v2,
}


if __name__ == "__main__":
    os.makedirs(os.path.join(HERE, "STL"), exist_ok=True)
    for n, fn in PARTS.items():
        s = fn()
        cq.exporters.export(s, os.path.join(HERE, "STL", f"{n}_v2.stl"), tolerance=0.02, angularTolerance=0.1)
        bb = s.val().BoundingBox()
        print(f"{n}_v2: {s.val().Volume() / 1000:.1f} cm³  bbox X {bb.xmin:.1f}…{bb.xmax:.1f} Y {bb.ymin:.1f}…{bb.ymax:.1f} Z {bb.zmin:.1f}…{bb.zmax:.1f}")
