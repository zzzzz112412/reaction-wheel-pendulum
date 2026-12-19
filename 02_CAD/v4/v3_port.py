"""把 v3/api_scripts/j_parts.cs 里的摆臂和轴承座逐条翻译成 CadQuery（几何完全一致），
作为 V4 改造的基础。build_v4.py 在这上面加造型；这里不加任何新东西。"""
import math
import cadquery as cq
from common import *


def arm_v3():
    L = L_ARM
    a = circ_xy(0, 0, 11, 0, 14)
    a = a.union(poly_xy([(-8, -20), (8, -20), (8, -6), (-8, -6)], 0, 14))
    a = a.union(poly_xy([(-8, 5), (8, 5), (8, L - 10), (-8, L - 10)], 0, 8))
    a = a.union(circ_xy(0, L, 21, -1, 8))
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
    return a


def seat_outline_wp(z0, z1):
    return (cq.Workplane("XY", origin=(0, 0, z0)).moveTo(-15, YP).lineTo(15, YP).lineTo(15, 0)
            .threePointArc((0, 15), (-15, 0)).close().extrude(z1 - z0))


def rear_plate(s):
    s = s.union(box(-20, 20, YP, 20, RPZ0, RPZ1))
    s = s.cut(circ_xy(0, 0, 9, RPZ0 - 1, RPZ1 + 1))
    a = 15 / math.sqrt(2)
    for x, y in [(a, a), (-a, a), (a, -a), (-a, -a)]:
        s = s.cut(circ_xy(x, y, 1.25, RPZ0 - 1, RPZ1 + 1))
    return s


def saddle(s, halfW, flangeHalfW, topBoltX, topBoltZ):
    s = s.union(box(-halfW, halfW, -38, YP, -31.85, -26.85))
    s = s.union(box(-halfW, halfW, -38, YP, -57.15, -52.15))
    s = s.cut(circ_xy(0, -33, 2.75, -58, -26))
    if flangeHalfW > 0:
        s = s.union(box(-flangeHalfW, flangeHalfW, YP, YP + 6, -52.15, -31.85))
    s = s.cut(cyl_y(topBoltX, topBoltZ, 2.75, YP - 1, YP + 40))
    s = s.cut(cyl_y(-topBoltX, topBoltZ, 2.75, YP - 1, YP + 40))
    return s


def bore_profile(boreD):
    Rb = boreD / 2
    return [(0, -36), (Rb + .5, -36), (Rb + .5, -35), (Rb, -34.5), (Rb, -30.5), (6, -30.5), (6, -5.5),
            (Rb, -5.5), (Rb, -1.5), (Rb + .5, -1), (Rb + .5, 0), (0, 0)]


RIB_N, RIB_W, RIB_TIP_D = 6, 1.2, 15.8   # 12-19 第 2 轮：FDM 压筋孔（孔 Ø16.6 + 6 条筋，筋顶 Ø15.8 → 688 外圈 Ø16 过盈 0.2）


def bearing_ribs(boreD):
    """688 两个孔里的压筋：轴向贯穿直段，入口 0.8 mm 一段只到一半高当导向。FDM 打出来的筋会被外圈挤扁一点，
    径向固持靠筋，不靠 638 填缝（胶只是附加）。轴向：两个外圈分别被预紧顶在各自孔底台肩上（背靠背），不会被拔出。"""
    import math
    out = None
    Rb, rt = boreD / 2, RIB_TIP_D / 2
    for z0, z1, zlead in ((-5.5, -2.3, (-2.3, -1.5)), (-33.7, -30.5, (-34.5, -33.7))):
        for k in range(RIB_N):
            a = 360.0 / RIB_N * k + 30.0
            r = box(rt, Rb + 0.3, -RIB_W / 2, RIB_W / 2, z0, z1)
            r = r.union(box((rt + Rb) / 2, Rb + 0.3, -RIB_W / 2, RIB_W / 2, *zlead))
            # box(x0,x1,y0,y1,z0,z1) 在 XY 平面：径向沿 X，绕 Z 转到各角度
            r = r.rotate((0, 0, 0), (0, 0, 1), a)
            out = r if out is None else out.union(r)
    return out


def seat_v3(boreD, marks, extra=None, ribs=False):
    """extra(s) 在打孔之前被调用，用来加 V4 的造型，保证功能孔最后切、不被造型改动。"""
    s = seat_outline_wp(-35, -1)
    s = s.union(poly_xy([(-15, YP), (15, YP), (15, 0), (12, 0), (12, -12), (-12, -12), (-12, 0), (-15, 0)], RPZ1, -35))
    s = rear_plate(s)
    s = saddle(s, 15, 26, 21, -42)
    if extra:
        s = extra(s)
    s = s.cut(rev_z(bore_profile(boreD)))
    if ribs:
        s = s.union(bearing_ribs(boreD))
    s = s.cut(box(-10, 10, YP - 1, -11, -26, -8))
    for k in range(marks):
        x0 = 12 + 3 * k
        s = s.cut(box(x0, x0 + 1.5, 18.5, 21, RPZ0 - 1, RPZ1 + 1))
    return s


def v4tray_v3():
    cx, cz = -80, -55
    t = box(cx - 28, cx + 28, YP, YP + 3, cz - 28, cz + 28)
    t = t.union(box(cx - 36, cx + 36, YP, YP + 3, -52.15, -31.85))
    t = t.union(box(cx - 28, cx + 28, YP - 8, YP, -31.85, -28.85))
    t = t.union(box(cx - 28, cx + 28, YP - 8, YP, -55.15, -52.15))
    for dx in (-23, 23):
        for dz in (-23, 23):
            t = t.union(cyl_y(cx + dx, cz + dz, 3, YP + 3, YP + 8))
    for dx in (-23, 23):
        for dz in (-23, 23):
            t = t.cut(cyl_y(cx + dx, cz + dz, 1.05, YP + 1, YP + 9))
    t = t.cut(cyl_y(cx - 32, -42, 2.75, YP - 1, YP + 4))
    t = t.cut(cyl_y(cx + 32, -42, 2.75, YP - 1, YP + 4))
    t = t.cut(box(cx - 15, cx + 15, YP - 1, YP + 4, cz - 22, -56))
    return t


def profile2020(x0=-150.0, x1=150.0):
    yc, zc = YP - 10, (PZF + PZB) / 2
    h, s, d = 10, 3, 6
    p = [(yc - h, zc - h), (yc - h, zc - s), (yc - h + d, zc - s), (yc - h + d, zc + s), (yc - h, zc + s),
         (yc - h, zc + h), (yc - s, zc + h), (yc - s, zc + h - d), (yc + s, zc + h - d), (yc + s, zc + h),
         (yc + h, zc + h), (yc + h, zc + s), (yc + h - d, zc + s), (yc + h - d, zc - s), (yc + h, zc - s),
         (yc + h, zc - h), (yc + s, zc - h), (yc + s, zc - h + d), (yc - s, zc - h + d), (yc - s, zc - h)]
    w = cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(p).close().extrude(x1 - x0)
    return w.cut(cyl_x(yc, zc, 2.1, x0 - 1, x1 + 1))


def clamp_env(xc):
    w = 12
    c = box(-w, w, YP, YP + 10, -48, -36)
    c = c.union(box(-w, w, YP + 10, YP + 22, -50, -17))
    c = c.union(box(-w, w, -95, YP + 10, -29, -17))
    c = c.union(box(-w, w, -95, -73, -60, -29))
    return c.translate((xc, 0, 0))
