"""V4 造型件：摆臂_v4、走线槽盖、轴承座_v4、2020 端盖、G 字夹罩。
功能几何（孔、配合面、夹紧、轴承孔）全部来自 v3_port.py，一个数字都没改；这里只加造型。"""
import math
import cadquery as cq
from common import *
import v3_port as V3


# ---------------------------------------------------------------- 摆臂
def arm_v4():
    """和 摆臂_v3 功能完全一样，只改外形：
    1) 平面轮廓里臂身和毂/端盘的内角加 R6 过渡（v3 是直角）；
    2) 外端面（z = 8 / 14）和内端面外轮廓统一 C0.8；
    3) 走线槽不变，槽盖另做（arm_cover），扣在槽里，不削弱臂。"""
    L = L_ARM
    # 2D 轮廓：毂 r11 + 臂身 16 宽 + 端盘 r21，内角圆角用 offset(+R) 再 offset(−R)
    R = 6.0
    base = (cq.Workplane("XY").circle(11).extrude(8)
            .union(poly_xy([(-8, -20), (8, -20), (8, -6), (-8, -6)], 0, 8))
            .union(poly_xy([(-8, 0), (8, 0), (8, L), (-8, L)], 0, 8))
            .union(circ_xy(0, L, 21, 0, 8)))
    # 内角圆角：选 Z 向的凹边
    try:
        base = base.edges("|Z").edges(cq.selectors.BoxSelector((-8.5, 6, -1), (8.5, 12, 9))).fillet(R)
    except Exception as e:
        print("hub fillet skipped", e)
    try:
        base = base.edges("|Z").edges(cq.selectors.BoxSelector((-8.5, L - 21, -1), (8.5, L - 15, 9))).fillet(R)
    except Exception as e:
        print("tip fillet skipped", e)
    # 统一倒角：臂身+端盘的外端面（z = 8，毂以外）和内端面（z = 0）外轮廓
    try:
        base = base.faces(">Z").edges(cq.selectors.BoxSelector((-30, 12.5, 7), (30, L + 30, 9))).chamfer(CH)
    except Exception as e:
        print("beam top chamfer skipped", e)
    try:
        base = base.faces("<Z").edges().chamfer(CH)
    except Exception as e:
        print("beam bottom chamfer skipped", e)
    hub_top = circ_xy(0, 0, 11, 8, 14).union(poly_xy([(-8, -20), (8, -20), (8, -6), (-8, -6)], 8, 14))
    try:
        hub_top = hub_top.faces(">Z").edges().chamfer(CH)
    except Exception as e:
        print("hub top chamfer skipped", e)
    a = base.union(hub_top)
    tip_back = circ_xy(0, L, 21, -1, CH + 0.05)
    try:
        tip_back = tip_back.faces("<Z").edges().chamfer(CH)
    except Exception as e:
        print("tip back chamfer skipped", e)
    a = a.union(tip_back)
    # ---- 以下是 v3 的功能特征，原样照搬
    a = a.union(circ_xy(0, 0, 4.9, -0.5, 0))
    a = a.cut(circ_xy(0, 0, 4.05, -1, 15))
    a = a.cut(poly_xy([(-0.5, -21), (0.5, -21), (0.5, -3), (-0.5, -3)], -1, 15))
    a = a.cut(cyl_x(-14, 7, 1.7, -9, 9))
    a = a.cut(cyl_x(-14, 7, 3.1, 5, 9))
    a = a.cut(hex_x(-14, 7, 5.7, -9, -5.4))
    a = a.cut(poly_xy([(-4.5, 16), (4.5, 16), (4.5, 96), (-4.5, 96)], 3, 9))
    for yt in (30, 80):
        a = a.cut(poly_xy([(-4.0, yt - .9), (-1.5, yt - .9), (-1.5, yt + .9), (-4.0, yt + .9)], -1, 9))
        a = a.cut(poly_xy([(1.5, yt - .9), (4.0, yt - .9), (4.0, yt + .9), (1.5, yt + .9)], -1, 9))
    for (x, y, r) in [(0, L, 6), (0, L + 9.5, 1.7), (0, L - 9.5, 1.7), (8, L, 1.7), (-8, L, 1.7)]:
        a = a.cut(circ_xy(x, y, r, -2, 9))
    a = a.cut(circ_xy(0, L, 18.25, -2, 1))
    a = a.cut(poly_xy([(14, L - 7), (22, L - 7), (22, L + 7), (14, L + 7)], -2, 1))
    a = a.cut(poly_xy([(-22, L - 7), (-14, L - 7), (-14, L + 7), (-22, L + 7)], -2, 1))
    # 造型：毂顶面一个指向电机的小三角（深 0.6），表示摆臂方向
    a = a.cut(tri_prism(0, 7.2, 3.0, 0.3, True, 13.4, 15))
    return a


def arm_cover():
    """走线槽盖：扣在臂身外端面上的“屋脊”（z 8 … 10.4），两侧 45° 斜面、顶上 5 mm 平台，
    两条 0.8 厚的导轨卡进 9 宽的槽里（12-18 起：单边 0.1 间隙 + 每条 3 个挤压凸点）。屋脊上一排三角窗，能看到里面的编织网管。
    槽是 y 16 … 96，盖只盖 y 24 … 90：靠毂一端留 8 mm、靠电机一端留 6 mm 敞口给线进出。"""
    y0, y1 = 24.0, 90.0
    sec = [(-8, 8), (8, 8), (8, 8.6), (2.5, 10.4), (-2.5, 10.4), (-8, 8.6)]
    # XZ 工作面：局部 x = X，局部 y = Z，法向 −Y → 从 y1 往 −Y 拉
    roof = cq.Workplane("XZ", origin=(0, y1, 0)).polyline(sec).close().extrude(y1 - y0)
    outline = (cq.Workplane("XY", origin=(0, 0, 7.9)).center(0, (y0 + y1) / 2)
               .slot2D(y1 - y0, 16, angle=90).extrude(3))
    c = roof.intersect(outline)
    # 12-18 按 FDM 改：原来导轨整条单边过盈 0.05，树脂精度才有意义；FDM 的槽一般打窄 0.1–0.2，整条导轨会塞不进。
    # 现在导轨单边留 0.1 间隙，每条导轨外侧 3 个挤压凸点（长 1.2、凸 0.3，名义过盈 0.2），装的时候凸点被槽壁刮掉一点，
    # 打宽打窄 0.15 以内都能卡住。
    rail_x = 4.5 - 0.1
    for sgn in (-1, 1):
        xs = sorted([sgn * rail_x, sgn * (rail_x - 0.8)])
        c = c.union(box(xs[0], xs[1], y0 + 3, y1 - 3, 6.0, 8.0))
        for yb in (y0 + 8, (y0 + y1) / 2, y1 - 8):
            bx = sorted([sgn * rail_x, sgn * (rail_x + 0.3)])
            c = c.union(box(bx[0], bx[1], yb - 0.6, yb + 0.6, 6.3, 8.0))
    # 三角窗（贯通），尖朝左右交替
    side, gap = 4.6, 1.1
    step = side / 2 + gap / math.sin(math.radians(60))
    h = side * math.sqrt(3) / 2
    y = y0 + 7.0
    k = 0
    while y < y1 - 6.5:
        tri = tri_prism(0, 0, side, 0.45, k % 2 == 0, 7.0, 11).rotate((0, 0, 0), (0, 0, 1), 90)
        dx = (h / 6) if k % 2 == 0 else -(h / 6)
        c = c.cut(tri.translate((dx, y, 0)))
        y += step
        k += 1
    return c


# ---------------------------------------------------------------- 轴承座
def seat_style(s):
    # 1) 统一倒角：前端面（Z = −1，朝摆臂）外轮廓、后板四周、底座翼板竖边
    for sel, desc, c in [(cq.selectors.BoxSelector((-16, -24, -1.2), (16, 16, -0.8)), "front face", 2.0),
                      (cq.selectors.BoxSelector((-21, -24, -58.7), (21, 21, -58.3)), "rear plate back", 1.5),
                      (cq.selectors.BoxSelector((25.5, -17.5, -53), (26.5, -16.5, -31)), "flange top +x", 3.0),
                      (cq.selectors.BoxSelector((-26.5, -17.5, -53), (-25.5, -16.5, -31)), "flange top -x", 3.0)]:
        for cc in (c, 1.2, CH):      # 大倒角做不出来就退一档
            try:
                s = s.edges(sel).chamfer(cc)
                break
            except Exception:
                continue
        else:
            print("seat chamfer skipped", desc)
    return s


def tri_band_on_side(xface, s_ref, y_lo, y_hi, z_lo, z_hi, depth=1.0, wall_min=1.4, side=6.0):
    """在 x = xface 的侧面上，y∈[y_lo,y_hi]、z∈[z_lo,z_hi] 区域排三角盲孔。
    每个三角先在 s_ref（未开孔的 v3 实体）里检查：深度 depth + wall_min 的棱柱必须全部在实体里，
    这样保证孔底到内腔/轴承孔/螺栓孔至少还有 wall_min。返回要切掉的实体和个数。"""
    hh = side * math.sqrt(3) / 2
    cy, cz = (y_lo + y_hi) / 2, (z_lo + z_hi) / 2
    pts = tri_lattice(z_hi - z_lo, y_hi - y_lo, side=side, pitch=side + 3.0, row=side * 0.87 + 1.6, margin=0.5)
    sgn = 1 if xface > 0 else -1
    ref = s_ref.val()
    cut = None
    n_ok = n_all = 0
    for (u, v, up) in pts:
        n_all += 1
        z, y = cz + u, cy + v

        def prism(d):
            p = tri_prism(0, 0, side, TRI_R, up, 0, d)          # 在 XY 平面，沿 +Z
            # 把三角的 x→Z、y→Y，挤出方向 +Z → −sgn·X
            p = p.rotate((0, 0, 0), (0, 1, 0), -90 * sgn)        # +Z → −sgn X
            return p.translate((xface + sgn * 0.01, y, z))
        test = prism(depth + wall_min)
        v_in = test.val().intersect(ref).Volume()
        if v_in < 0.985 * test.val().Volume():
            continue
        n_ok += 1
        p = prism(depth + 0.5).translate((sgn * 0.5, 0, 0))     # 从面外 0.5 开始切，深 depth
        cut = p if cut is None else cut.union(p)
    return cut, n_ok, n_all


def seat_v4(boreD, marks, ribs=False):
    ref = V3.seat_v3(boreD, marks)
    cuts = []
    info = []
    for xf in (15.0, -15.0):
        c, n_ok, n_all = tri_band_on_side(xf, ref, -16.5, -0.5, -54.0, -3.0)   # 12-18：上沿 −1.5 → −3.0，离前端面 C2 倒角留 1 mm 以上
        info.append((xf, n_ok, n_all))
        if c is not None:
            cuts.append(c)

    def extra(s):
        s = seat_style(s)
        for c in cuts:
            s = s.cut(c)
        return s
    s = V3.seat_v3(boreD, marks, extra=extra, ribs=ribs)
    return s, info


# ---------------------------------------------------------------- 2020 端盖
def end_cap(sign=+1, x_end=150.0):
    """2020 欧标型材端盖：3 mm 面板 C1 倒角 + 中心 Ø4.2 孔里的十字弹性销 + 4 个卡进槽口的定位键。
    局部：面板在 x = 0 … 3（朝外），销/键往 −x 插进型材。sign=−1 时镜像到左端。"""
    yc, zc = YP - 10, (PZF + PZB) / 2
    plate = box(0, 3, -10, 10, -10, 10)
    plate = plate.edges("|X").fillet(1.5)
    plate = plate.faces(">X").edges().chamfer(1.0)
    # 中心销：Ø4.4 外接的十字筋（四瓣），长 7，前端导向倒角
    pin = None
    for ang in (0, 90):
        b = box(-7, 0, -0.6, 0.6, -2.2, 2.2).rotate((0, 0, 0), (1, 0, 0), ang)
        pin = b if pin is None else pin.union(b)
    pin = pin.union(cyl_x(0, 0, 1.4, -7, 0))
    plate = plate.union(pin)
    # 定位键：卡进 4 个槽口（槽宽 6，键 5.6 × 1.6，深 4），离面 0.4–2.0
    for ang in (0, 90, 180, 270):
        k = box(-4, 0, -2.8, 2.8, 10 - 2.0, 10 - 0.4).rotate((0, 0, 0), (1, 0, 0), ang)
        plate = plate.union(k)
    # 面板上的三角徽记（深 0.6）
    t = tri_prism(0, 0, 7.0, 0.5, True, 0, 1).rotate((0, 0, 0), (0, 1, 0), 90).translate((3 - 0.6, 0, 0))
    plate = plate.cut(t)
    plate = plate.translate((0, yc, zc))
    if sign < 0:
        plate = plate.mirror("YZ")
    plate = plate.translate((x_end, 0, 0))
    return plate


# ---------------------------------------------------------------- G 字夹罩
CLAMP = dict(W=24.0, T=12.0, Z_FRONT=-17.0, Y_TOP=-1.0, BAR_H=12.0, Z_BAR_BACK=-50.0, Y_BOTTOM=-90.0)


def clamp_hood(xc=CLAMP_X[1], p=CLAMP, clr=0.8, t=1.6, dy=DY_BASE):
    """罩住 G 字夹的上横梁和桌沿外的竖梁（按 v3 的 G字夹包络：宽 24、竖梁厚 12）。
    从上面套下去，靠在上横梁顶面；底部和背面敞开，不碰丝杆和桌子。
    先量你买到的夹子，再改 CLAMP 里的 W / T 重新导出（见 README）。"""
    W, T = p["W"], p["T"]
    zf = p["Z_FRONT"]
    x0, x1 = -W / 2 - clr - t, W / 2 + clr + t
    # 外壳：上横梁段 + 竖梁段
    top_outer = box(x0, x1, p["Y_TOP"] - p["BAR_H"] - clr - 2.0, p["Y_TOP"] + clr + t, p["Z_BAR_BACK"] - clr - t, zf + clr + t)
    front_outer = box(x0, x1, p["Y_BOTTOM"], p["Y_TOP"] + clr + t, zf - T - clr, zf + clr + t)
    outer = top_outer.union(front_outer)
    try:
        outer = outer.edges("|Y").chamfer(2.5)
    except Exception as e:
        print("hood vertical chamfer skipped", e)
    try:   # 正面顶上那条横棱切一个大斜面
        outer = outer.edges("|X").edges(cq.selectors.BoxSelector((x0 - 1, p["Y_TOP"], zf), (x1 + 1, p["Y_TOP"] + clr + t + 1, zf + clr + t + 1))).chamfer(5.0)
    except Exception as e:
        print("hood front bevel skipped", e)
    inner_top = box(-W / 2 - clr, W / 2 + clr, p["Y_TOP"] - p["BAR_H"] - clr - 10, p["Y_TOP"] + clr, p["Z_BAR_BACK"] - clr - t - 1, zf + clr)
    inner_front = box(-W / 2 - clr, W / 2 + clr, p["Y_BOTTOM"] - 1, p["Y_TOP"] + clr, zf - T - clr - 1, zf + clr)
    h = outer.cut(inner_top).cut(inner_front)
    # 正面三角纹（盲孔 1.2 深），两列交错，和轴承座侧面同一尺寸
    zface = zf + clr + t
    side = 6.0
    for j in range(8):
        y = -16 - j * 8.6
        for i, x in enumerate((-4.6, 4.6)):
            up = (i + j) % 2 == 0
            h = h.cut(tri_prism(x, y, side, 0.6, up, zface - 1.2, zface + 1))
    return h.translate((xc, dy, 0))   # 小车版：夹子夹 2040 顶面，整体比 V3 低 39 mm


if __name__ == "__main__":
    import time
    t0 = time.time()
    a = arm_v4(); print("arm", a.val().Volume(), time.time() - t0)
    c = arm_cover(); print("cover", c.val().Volume())
    s, info = seat_v4(16.05, 1); print("seat", s.val().Volume(), info, time.time() - t0)
    e = end_cap(); print("cap", e.val().Volume())
    h = clamp_hood(); print("hood", h.val().Volume(), time.time() - t0)
