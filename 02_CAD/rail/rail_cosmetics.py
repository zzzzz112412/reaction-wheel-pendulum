"""导轨外观件（第 2 轮，2026-12-15）：让导轨这一半和 V4 摆、电子舱用同一套造型语言。

  电机罩          （第 5 轮：顶面三角纹改成通孔散热）罩住裸露的 42 步进（灰色铁块是整机里最“不像产品”的东西）：45° 竖向切面 + 顶面三角纹，
                  内壁 4 条挤压筋（1.2 宽）直接卡在电机机身上，不用螺丝
  刻度尺 ×2 段    贴在 2040 前面（观众那一面），−150…+150 mm 刻度，±140 软限位三角标，±150 以外斜纹警示区（限位开关在 150 ± 3 动作）；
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
# 12-18 按 FDM 改：原来 4 mm 宽的筋过盈 0.15，FDM 内腔一般再小 0.1–0.2，4 mm 宽的 PETG 筋压不动，罩子会装不上或撑裂。
# 现在内壁间隙 0.35，筋改成 1.2 mm 宽的挤压筋（名义过盈 0.2），窄筋装的时候会被机身刮掉一点，打大打小都能卡住。
GAP = 0.35              # 内壁到机身的间隙
RIB = 0.55              # 挤压筋凸出（名义过盈 0.2）
RIB_W = 1.2             # 挤压筋宽度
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
    # 内腔四角倒角 2.0（12-19：原来 3.67，比 NEMA17 机身的角倒角小的电机会顶住；2.0 时机身角倒角 ≥ 1.3 就能进）
    inner = _octo_prism(cx - hi, cx + hi, cz - hi, cz + hi, 2.0, y0 - 1, y_in)
    h = outer.cut(inner)
    try:
        h = h.faces(">Y").edges().chamfer(1.6)
    except Exception:
        pass
    # 压配筋：四面中间各一条竖筋
    for (dx, dz, sx, sz) in ((hi - RIB, 0, RIB, RIB_W), (-hi, 0, RIB, RIB_W), (0, hi - RIB, RIB_W, RIB), (0, -hi, RIB_W, RIB)):
        x0 = cx + dx if sx == RIB else cx - sx / 2
        z0 = cz + dz if sz == RIB else cz - sz / 2
        h = h.union(box((x0, x0 + sx), (y0 + 3, y_in - 3), (z0, z0 + sz)))
    # 背面出线槽（从下沿往上，开口朝下）
    h = h.cut(box((cx - CABLE_W / 2, cx + CABLE_W / 2), (y0 - 1, y_in - 8), (cz - ho - 1, cz - hi + 0.5)))
    # 顶面三角纹：第 5 轮改成通孔当散热口（电机背面离顶盖 1.5 mm，热气从这里出、背面出线槽进风），
    # 这样全部零件可以用同一种普通树脂。和飞轮/轴承座的三角镂空同一套比例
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
            tz -= s * hgt / 6   # 12-18：按外接框中心对齐，三角之间的筋从 0.6 mm 变 1.26 mm（FDM 至少 3 道线）
            pts = [(tx - side / 2, tz - s * hgt / 3), (tx + side / 2, tz - s * hgt / 3), (tx, tz + s * 2 * hgt / 3)]
            t = cq.Workplane("XZ", origin=(0, y1 + 0.01, 0)).polyline([(x, z) for x, z in pts]).close().extrude(TOP + 0.6)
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
    # ±150 以外：斜纹警示区（12-19：限位开关动作 150 ± 3，缓冲柱 157）
    for sgn in (-1, 1):
        x0 = CENTRE_X + sgn * 150
        if not (xa <= x0 <= xb):
            continue
        for k in range(0, 8):  # 15 mm 宽，到 165
            xs = x0 + sgn * (1.5 + k * 2.4)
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
    # 12-19：指针片原来在 Z −29.5…−27.5，往下经过 MGN12H 滑块前面（滑块前沿 Z −28.5）时和滑块重叠 1 mm（新加的静态检查查出来的）。
    # 挪到滑块前面 0.5 mm：Z −28.0…−26.0，离刻度尺 2 mm。
    zf0 = R.CAR_W / 2 - 42 + 0.5
    zf1 = zf0 + 2.0
    tip = S_Y[1] + 1.5                             # 指针尖离刻度尺上沿 1.5 mm
    fin = cq.Workplane("XY", origin=(0, 0, zf0)).polyline(
        [(x - 5, R.PL_Y[1]), (x + 5, R.PL_Y[1]), (x + 5, R.PL_Y[0] - 4), (x, tip), (x - 5, R.PL_Y[0] - 4)]).close().extrude(zf1 - zf0)
    return p.union(fin)


# ---------------------------------------------------------------- F 夹垫块（第 4 轮）
# F 夹的固定钳口在导杆顶端、离导杆有“喉深”那么远。导杆贴着桌沿（Z −32 外面），喉深 50–80 的夹子
# 钳口会落在 Z −80 … −110，已经在 2040（Z −72…−32）后面了，直接夹只压到桌面。
# 垫块：上板压在 2040 顶面并用 1 × M5（居中） 拧进顶面后槽（Z −62）的 T 型螺母；后半段是实心脚，坐在桌面上，
# 顶面一直延伸到 Z −128。钳口落在 Z −40 … −125 任何地方都能把 2040 压住，不用量夹子。
FC_W = 24.0                    # 垫块 X 宽
# 12-19（外部评审）：①原来脚和压板之间隔着 0.4 mm，是两块不相连的实体；②右垫块的脚（Z 到 −128）伸进驱动座电控盒（Z −150…−112），
# F 夹钳口也压在电控盒盖（顶面 Y −47）上。改：脚只到 Z −110（离电控盒 2 mm），顶面升到 Y −44（比盒盖高 3 mm，钳口从盒盖上方过去），
# 型材后面加一段实心桥把脚和压板连成一体。F 夹选开口 200（桌 118 + 2040 20 + 垫块 18 + 钳口垫）。
FC_TOP = -44.0                 # 垫块顶面（2040 顶面 −62 上面 18 mm）
FC_Z = (-110.0, -33.0)         # 前沿离桌沿 1 mm；后沿离驱动座电控盒 2 mm
FC_X = (-375.0, 293.0)         # 12-19 第 2 轮：垫块 30→24 宽、+X 外移 3，让开驱动座 +X 耳座的 M5 扳手通道（273±4.75）； 两个夹子的位置（+X 比 V4 的 CLAMP_X 再往外 5 mm，离摆远一点；垫块外沿和 2040 端面齐）


def clamp_pad(xc):
    x = (xc - FC_W / 2, xc + FC_W / 2)
    p = box(x, (R.BASE_Y[1], FC_TOP), (R.BASE_Z[0], FC_Z[1]))           # 压在 2040 上的板
    p = p.union(box(x, (R.TABLE_Y, FC_TOP), (FC_Z[0], R.BASE_Z[0] - 0.4)))  # 坐在桌面上的脚（和型材后面留 0.4）
    p = p.union(box(x, (R.BASE_Y[1], FC_TOP), (FC_Z[0], R.BASE_Z[0] + 1.0)))  # 型材顶面以上的桥，把脚和压板连成一块
    p = R.chamfer_all(p, 0.8)
    # 先倒主体外边，再加直壁定位键，避免根部内倒角跨出型材槽口。
    # 定位键宽 5.8、深 2。中间留 12 mm，避开长度 ≤10 的 T 螺母及 M5 通孔。
    for a, b in ((xc - 9, xc - 6), (xc + 6, xc + 9)):
        p = p.union(box((a, b), (R.BASE_Y[1] - 2.0, R.BASE_Y[1]), (R.SLOT_ACC_Z - 2.9, R.SLOT_ACC_Z + 2.9)))
    for dx in (0.0,):   # 一颗居中 M5（防转靠底面定位键）
        p = p.cut(cyl_y(xc + dx, R.SLOT_ACC_Z, R.BASE_Y[1] - 3, FC_TOP + 1, R.M5_CL))
        p = p.cut(cyl_y(xc + dx, R.SLOT_ACC_Z, R.BASE_Y[1] + 6.6, FC_TOP + 1, R.M5_HEAD))   # 第 4 轮收口：头下 6.6（和其它件统一），M5×12 名义伸入 5.4，不用垫片
    # 脚底掏空省料（留 2.5 壁），顶面压钳口的地方保持实心 5 mm
    p = p.cut(box((x[0] + 2.5, x[1] - 2.5), (R.TABLE_Y - 1, FC_TOP - 5.0), (FC_Z[0] + 2.5, R.BASE_Z[0] - 3.0)))
    # 顶面 3 道防滑浅槽（0.6 深），也是和电机罩一样的横纹
    for z in (-100.0, -90.0, -80.0):
        p = p.cut(box((x[0] - 1, x[1] + 1), (FC_TOP - 0.6, FC_TOP + 1), (z - 0.6, z + 0.6)))
    return p


def fclamp_env(xc, throat=70.0, bar=(20.0, 8.0)):
    """F 夹近似外形（查干涉用，不打印）：固定钳口朝上，导杆贴桌沿外面竖着，丝杆手柄在桌面下面。
    导杆按最坏情况放：20 mm 那一边沿 Z（离桌沿往外 20 mm）。"""
    bz0 = R.BASE_Z[1] + 1.0                                 # 导杆内面离桌沿 1 mm
    bw = bar[1] / 2
    jaw_y = (FC_TOP, FC_TOP + 22.0)
    c = box((xc - bw, xc + bw), (R.TABLE_Y - 118 - 40, jaw_y[1] + 8), (bz0, bz0 + bar[0]))
    c = c.union(box((xc - 11, xc + 11), jaw_y, (bz0 - throat - 8, bz0 + bar[0])))
    c = c.union(box((xc - 11, xc + 11), (R.TABLE_Y - 118 - 22, R.TABLE_Y - 118), (bz0 - throat - 8, bz0 + bar[0])))
    return c


PARTS = {
    "电机罩": motor_hood,
    "刻度尺_-X": lambda: scale_strip(-1),
    "刻度尺_+X": lambda: scale_strip(+1),
    "小车转接板": carriage_plate_v2,
    "F夹垫块": lambda: clamp_pad(FC_X[1]).translate((-FC_X[1], 0, 0)),
}


if __name__ == "__main__":
    os.makedirs(os.path.join(HERE, "STL"), exist_ok=True)
    for n, fn in PARTS.items():
        s = fn()
        cq.exporters.export(s, os.path.join(HERE, "STL", f"{n}_v2.stl"), tolerance=0.02, angularTolerance=0.1)
        bb = s.val().BoundingBox()
        print(f"{n}_v2: {s.val().Volume() / 1000:.1f} cm³  bbox X {bb.xmin:.1f}…{bb.xmax:.1f} Y {bb.ymin:.1f}…{bb.ymax:.1f} Z {bb.zmin:.1f}…{bb.zmax:.1f}")
