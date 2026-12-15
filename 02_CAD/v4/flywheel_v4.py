"""飞轮_v4：镂空辐条 + 金属配重环 + 双色刻度环。
局部坐标：Z = 电机轴，z = 0 是贴转子顶面的面，z = +4 是朝外（观众一侧）的外端面；
总装里平移到 (0, 120, 34)（转子顶面 Z = 34，见 j_asm.cs）。
和飞轮_v2 的接口完全相同：3 × M2（r = 6.2，Ø4.2 × 2 沉孔），中心 Ø3 通孔 + 电机侧 Ø8 × 2 让位，
轮缘 6 个 M4 孔在 r = 55（角度 0/60/…/300）。外包络不超过 v2（Ø120，z −8 … 4），
所以 v3 的整圈干涉扫描结果仍然有效。"""
import math
import cadquery as cq
from common import *

P = dict(
    R_OUT=60.0,        # 外半径（同 v2）
    F=4.0,             # 外端面 z
    RIM_RI=51.0,       # 轮缘内半径（v2 是 50）
    RIM_Z0=-4.0,       # 轮缘背面 z（v2 是 −8，轮缘缩短 4 mm，把质量让给金属环）
    BEZ_RI=42.0,       # 刻度环座内半径
    BEZ_Z0=1.0,        # 刻度环座背面 z
    HUB_R=10.0,
    N_SPOKE=6,
    SPOKE_W_HUB=6.0, SPOKE_W_RIM=4.0,
    WIN_R0=13.0, WIN_FIL=2.5,
    RING_T=1.0,        # 金属环厚度（1.0 黄铜 / 1.0 304 不锈钢）
    RING_RI=50.0, RING_RO=58.5,
    BOLT_R=55.0, BOLT_D_TAP=3.3, BOLT_D_CLR=4.4,
    ACC_T=1.0,         # 刻度环厚度
    ACC_RI=42.6, ACC_RO=49.6,
    TAB_R0=47.0, TAB_W=5.0, TAB_D=7.0,
    CLR=0.15,          # 嵌件和槽的单边间隙
)


def _ring(ri, ro, z0, z1):
    return rev_z([(ri, z0), (ro, z0), (ro, z1), (ri, z1)])


def _tabs(p, grow=0.0, z0=0.0, z1=1.0):
    """6 个压片：从 TAB_R0 伸到螺栓位置，末端是 Ø TAB_D 圆盘。"""
    out = None
    for k in range(6):
        a = math.radians(60 * k)
        w = p["TAB_W"] / 2 + grow
        r0, r1 = p["TAB_R0"] - grow, p["BOLT_R"]
        pts = [(r0, -w), (r1, -w), (r1, w), (r0, w)]
        neck = cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)
        disk = cq.Workplane("XY", origin=(0, 0, z0)).center(p["BOLT_R"], 0).circle(p["TAB_D"] / 2 + grow).extrude(z1 - z0)
        t = neck.union(disk).rotate((0, 0, 0), (0, 0, 1), 60 * k)
        out = t if out is None else out.union(t)
    return out


def window(p, k):
    """两根辐条之间的窗口（圆角“扇形三角”）。"""
    n = p["N_SPOKE"]
    a0 = 360 / n * k
    a1 = a0 + 360 / n
    r0, r1 = p["WIN_R0"], p["BEZ_RI"]
    pts = []
    # 辐条宽度沿半径线性变化：在半径 r 处，窗口边离辐条中线 w(r)/2
    def w(r):
        t = (r - p["HUB_R"]) / (p["BEZ_RI"] - p["HUB_R"])
        return p["SPOKE_W_HUB"] + (p["SPOKE_W_RIM"] - p["SPOKE_W_HUB"]) * t
    N = 24
    side0 = [(r, math.degrees(math.asin(w(r) / 2 / r))) for r in [r0 + (r1 - r0) * i / N for i in range(N + 1)]]
    # 边 1：沿辐条 a0 的左侧，从内到外
    for r, da in side0:
        pts.append((r * math.cos(math.radians(a0 + da)), r * math.sin(math.radians(a0 + da))))
    # 外弧
    da1 = side0[-1][1]
    for i in range(1, N):
        a = a0 + da1 + (a1 - a0 - 2 * da1) * i / N
        pts.append((r1 * math.cos(math.radians(a)), r1 * math.sin(math.radians(a))))
    # 边 2：沿辐条 a1 的右侧，从外到内
    for r, da in reversed(side0):
        pts.append((r * math.cos(math.radians(a1 - da)), r * math.sin(math.radians(a1 - da))))
    # 内弧
    da0 = side0[0][1]
    for i in range(1, N):
        a = a1 - da0 - (a1 - a0 - 2 * da0) * i / N
        pts.append((r0 * math.cos(math.radians(a)), r0 * math.sin(math.radians(a))))
    R = p["WIN_FIL"]
    return (cq.Workplane("XY").polyline(pts).close().offset2D(-R).offset2D(R))


def body(p=P):
    F = p["F"]
    b = _ring(p["RIM_RI"], p["R_OUT"], p["RIM_Z0"], F)
    b = b.union(_ring(p["BEZ_RI"] - 0.01, p["RIM_RI"] + 0.01, p["BEZ_Z0"], F))
    b = b.union(_ring(0, p["BEZ_RI"] + 0.01, 0, F))
    # 窗口（贯通），再统一倒圆角
    for k in range(p["N_SPOKE"]):
        win = window(p, k).extrude(F + 2).translate((0, 0, -1))
        b = b.cut(win)
    # 金属环 + 刻度环 的共用沉槽（外端面，深 RING_T）
    b = b.cut(_ring(p["ACC_RI"] - p["CLR"], p["RING_RO"] + p["CLR"], F - p["RING_T"], F + 1))
    # 压片槽（在金属环下面再深 ACC_T）
    b = b.cut(_tabs(p, grow=p["CLR"], z0=F - p["RING_T"] - p["ACC_T"], z1=F))
    # 轮毂：3 × M2 + 沉孔、中心孔、电机侧让位
    for k in range(3):
        a = math.radians(120 * k)
        x, y = 6.2 * math.cos(a), 6.2 * math.sin(a)
        b = b.cut(circ_xy(x, y, 1.1, -1, F + 1))
        b = b.cut(circ_xy(x, y, 2.1, F - 2, F + 1))
    b = b.cut(circ_xy(0, 0, 1.5, -1, F + 1))
    b = b.cut(circ_xy(0, 0, 4.0, -1, 2))
    # M4 孔：底孔 Ø3.3 攻丝，穿通
    for k in range(6):
        a = math.radians(60 * k)
        b = b.cut(circ_xy(p["BOLT_R"] * math.cos(a), p["BOLT_R"] * math.sin(a), p["BOLT_D_TAP"] / 2, p["RIM_Z0"] - 1, F + 1))
    # 外缘：外端面外棱 C0.8，背面内外棱 C0.8
    try:
        b = b.faces(">Z").edges(cq.selectors.RadiusNthSelector(-1) if False else "%CIRCLE").edges(
            cq.selectors.BoxSelector((-61, -61, F - 0.1), (61, 61, F + 0.1))).edges(
            cq.selectors.RadiusNthSelector(0, directionMax=True)).chamfer(CH)
    except Exception as e:
        print("outer chamfer skipped:", e)
    try:
        b = b.faces("<Z").edges().chamfer(CH)
    except Exception as e:
        print("back chamfer skipped:", e)
    # 外圆周一道装饰细槽（0.8 宽 × 0.5 深），z = −2.5
    b = b.cut(_ring(p["R_OUT"] - 0.5, p["R_OUT"] + 1, -2.9, -2.1))
    # 轮毂外端面的方向标记：一个小三角（深 0.6），在 60° 那根辐条上、尖朝外，对准 60° 的螺栓
    mark = tri_prism(0, 0, 3.0, 0.3, True, F - 0.6, F + 1).rotate((0, 0, 0), (0, 0, 1), -90).translate((8.3, 0, 0))
    b = b.cut(mark.rotate((0, 0, 0), (0, 0, 1), 60))
    return b


def accent(p=P):
    """刻度环（第二种颜色）：72 道刻线贯通，主刻度（每 60°，对准辐条/螺栓）是向内的三角。
    背面带 6 个压片，被金属环和 M4 螺栓压住，不用胶。"""
    F = p["F"]
    z1 = F
    z0 = F - p["ACC_T"]
    a = _ring(p["ACC_RI"], p["ACC_RO"], z0, z1)
    a = a.union(_tabs(p, grow=0.0, z0=z0 - p["ACC_T"], z1=z0))
    # 压片上的螺栓孔
    for k in range(6):
        ang = math.radians(60 * k)
        a = a.cut(circ_xy(p["BOLT_R"] * math.cos(ang), p["BOLT_R"] * math.sin(ang), p["BOLT_D_CLR"] / 2, z0 - 2, z1 + 1))
    # 刻线
    for k in range(72):
        ang = 5 * k
        if ang % 60 == 0:
            t = tri_prism(0, 0, 3.2, 0.25, True, z0 - 0.1, z1 + 0.1).rotate((0, 0, 0), (0, 0, 1), 90).translate((46.4, 0, 0))
            # 三角尖朝内
            t = tri_prism(0, 0, 3.2, 0.25, False, z0 - 0.1, z1 + 0.1).rotate((0, 0, 0), (0, 0, 1), -90).translate((46.6, 0, 0))
        else:
            r0 = 45.6 if ang % 15 == 0 else 46.8
            t = box(r0, 48.6, -0.35, 0.35, z0 - 0.1, z1 + 0.1)
        a = a.cut(t.rotate((0, 0, 0), (0, 0, 1), ang))
    return a


def metal_ring(p=P):
    """金属环：外 Ø117、内 Ø100、厚 1.0，6 × Ø4.4 孔在 r = 55。"""
    F = p["F"]
    r = _ring(p["RING_RI"], p["RING_RO"], F - p["RING_T"], F)
    for k in range(6):
        a = math.radians(60 * k)
        r = r.cut(circ_xy(p["BOLT_R"] * math.cos(a), p["BOLT_R"] * math.sin(a), p["BOLT_D_CLR"] / 2, F - 2, F + 1))
    return r


def metal_ring_2d(p=P):
    """激光切割用的 2D 轮廓（DXF）：取金属环的顶面，投到 XY。"""
    return metal_ring(p).faces(">Z").translate((0, 0, -p["F"]))


if __name__ == "__main__":
    b, a, m = body(), accent(), metal_ring()
    for n, s, rho in [("body", b, 1.2), ("accent", a, 1.2), ("metal(brass)", m, 8.5)]:
        v = s.val().Volume() / 1000
        print(n, "vol cm3", round(v, 2), "mass g", round(v * rho, 1), "bbox", s.val().BoundingBox().zmin, s.val().BoundingBox().zmax)
