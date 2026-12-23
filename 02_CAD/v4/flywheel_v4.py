"""飞轮_v4：后掠镂空辐条 + 金属配重环 + 刻在端面上的刻度。
局部坐标：Z = 电机轴，z = 0 是贴转子顶面的面，z = +4 是朝外（观众一侧）的外端面；
总装里平移到 (0, 120, 34)（转子顶面 Z = 34，见 j_asm.cs）。
和飞轮_v2 的接口兼容：3 × M2 径向长孔（r = 5.6…7.2，含 V2 的 6.2；Ø4.2 × 2 沉孔），中心 Ø3 通孔 + 电机侧 Ø8 × 2 让位，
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
    BEZ_RI=42.0,       # 刻度带内半径
    BEZ_Z0=1.0,        # 刻度带背面 z
    HUB_R=10.0,
    N_SPOKE=6,
    SPOKE_W_HUB=6.0, SPOKE_W_RIM=4.0,
    WIN_R0=13.0, WIN_FIL=2.5,
    SWEEP=22.0,        # 辐条后掠角（外端相对内端转过的角度）
    BEVEL=1.4,         # 窗口外端面 45° 斜边的深度（辐条看起来是带棱线的）
    RING_T=1.0,        # 金属环厚度（1.0 黄铜 / 1.0 304 不锈钢）
    RING_RI=50.0, RING_RO=58.5,
    BOLT_R=55.0, BOLT_D_TAP=3.3, BOLT_D_CLR=4.4,
    CLR=0.15,          # 嵌件和槽的单边间隙
)


# 小一号的飞轮（12-16）：外径 Ø100，径向尺寸按 100/120 缩小，轮毂、M2 长孔、厚度不变。
# 动力学对比见 01_Docs/calc/flywheel_size_results.md。和 Ø120 同一个轮毂接口，3 颗 M2 就能互换。
P100 = dict(P, R_OUT=50.0, RIM_RI=42.5, BEZ_RI=35.0, RING_RI=41.7, RING_RO=48.75, BOLT_R=45.8,
            SPOKE_W_HUB=5.5, SPOKE_W_RIM=3.6,
            BOLT_D_TAP=2.5, BOLT_D_CLR=3.4)   # 12-19：M4 → M3（和 Ø85 一样）。M4 的 Ø4.4 孔离环外缘只剩 0.75 mm 铜边，M3 留 1.25

# 再小一号（12-16 第二轮，现在的默认）：Ø85。径向尺寸按 85/120 缩小，轮毂 / M2 长孔 / 厚度不变。
# 金属环窄到 6 mm，M4 头会出边，所以环上改 6 × M3（底孔 Ø2.5 攻丝）。起摆 / 平衡仿真见 01_Docs/calc/flywheel_small_results.md。
P85 = dict(P, R_OUT=42.5, RIM_RI=36.1, BEZ_RI=29.75, RING_RI=35.4, RING_RO=41.4, BOLT_R=38.6,
           BOLT_D_TAP=2.5, BOLT_D_CLR=3.4, SPOKE_W_HUB=5.0, SPOKE_W_RIM=3.3)


# 精简版（12-22）：Ø100 全打印、不装金属环（不用激光切割、不攻丝、不用 M3 圆头螺栓）。外端面没有沉槽和 6 个孔，
# 轮缘背面加厚到 RIM_Z0_NR 把惯量补回来（V2 的包络是 z −8…4，电机侧干涉在精简版总装里重查）。
P100N = dict(P100, NO_RING=True)

HUB_BOSS = 2.0      # 电机侧轮毂凸台厚度：飞轮贴转子的面在局部 z = −HUB_BOSS，总装时整个飞轮外移这么多
HUB_BOSS_R = 12.5   # 凸台半径（Ø25，转子顶面约 Ø27）
BOLT_HUB_R = 6.2    # 3 × M2 孔所在半径（Ø12.4，商家图 + V2 实装）
# 12-18：中间让位从 Ø9.4 改 Ø8.4。Ø9.4 时让位和 Ø2.4 螺丝孔之间只剩 0.3 mm，FDM 打不出来（孔会和让位连成一片）；
# Ø8.4 留 0.8 mm（两道线）。V2 飞轮用 Ø8 × 2 让位在真电机上装过，Ø8.4 仍比它大 0.4。
HUB_RELIEF_R = 4.2
# 12-19 第 2 轮评审：原来沉孔 2 深、压紧 4 mm、M2×8 → 进转子 4 mm，转子 M2 孔深没有厂家数据，手册里的“先拧一颗到底试长度”
# 本身就可能顶到线圈，而且“露出 ≥ 4 就用”的判断是反的（露出 ≥ 压紧厚度 = 拧紧前就先顶底）。
# 现在照灯哥官方 2208 飞轮：压紧厚度 2.75、M2×6 → 进转子 3.25 mm，和官方件在同一款电机上完全一样，不用试。
CB_DEPTH = 3.25     # 沉孔深（轮毂总厚 6 → 头下 2.75）


def _ring(ri, ro, z0, z1):
    return rev_z([(ri, z0), (ro, z0), (ro, z1), (ri, z1)])


def window(p, k):
    """两根辐条之间的窗口（圆角“扇形三角”）。"""
    n = p["N_SPOKE"]
    a0 = 360 / n * k
    a1 = a0 + 360 / n
    r0, r1 = p["WIN_R0"], p["BEZ_RI"] + 0.02   # +0.02：窗口外沿切过轮毂圆盘的 0.01 重叠，不留 0.01 mm 的薄皮（12-18）
    pts = []
    # 辐条宽度沿半径线性变化：在半径 r 处，窗口边离辐条中线 w(r)/2
    def w(r):
        t = (r - p["HUB_R"]) / (p["BEZ_RI"] - p["HUB_R"])
        return p["SPOKE_W_HUB"] + (p["SPOKE_W_RIM"] - p["SPOKE_W_HUB"]) * t
    N = 24
    sw = lambda r: p["SWEEP"] * ((r - r0) / (r1 - r0)) ** 1.3   # 辐条后掠（度）
    side0 = [(r, math.degrees(math.asin(w(r) / 2 / r))) for r in [r0 + (r1 - r0) * i / N for i in range(N + 1)]]
    # 边 1：沿辐条 a0 的左侧，从内到外
    for r, da in side0:
        pts.append((r * math.cos(math.radians(a0 + da + sw(r))), r * math.sin(math.radians(a0 + da + sw(r)))))
    # 外弧
    da1 = side0[-1][1]
    for i in range(1, N):
        a = a0 + da1 + sw(r1) + (a1 - a0 - 2 * da1) * i / N
        pts.append((r1 * math.cos(math.radians(a)), r1 * math.sin(math.radians(a))))
    # 边 2：沿辐条 a1 的右侧，从外到内
    for r, da in reversed(side0):
        pts.append((r * math.cos(math.radians(a1 - da + sw(r))), r * math.sin(math.radians(a1 - da + sw(r)))))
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
        # 外端面 45° 斜边：同一个窗口轮廓往外放大 BEVEL，做成斜坡切掉
        bv = p["BEVEL"]
        try:
            ch = (window(p, k).extrude(bv + 0.01, taper=-45).translate((0, 0, F - bv)))
            b = b.cut(ch)
        except Exception:
            # 小飞轮（Ø85）上 taper 拉伸会失败：改成两条轮廓放样，效果一样
            lo = window(p, k).wires().val().translate(cq.Vector(0, 0, F - bv))
            hi = window(p, k).offset2D(bv).wires().val().translate(cq.Vector(0, 0, F + 0.01))
            b = b.cut(cq.Workplane("XY").add(cq.Solid.makeLoft([lo, hi], True)))
    # 金属环沉槽（外端面，深 RING_T）
    # 12-19：沉槽外侧保留唇边（宽 = R_OUT − RING_RO − CLR，Ø85 0.95 / Ø100 1.1 / Ø120 1.35 mm）。
    # 12-18 曾把槽开到外圆，但外端面贴床打印时槽底变成 7 mm 宽的悬空环（外端没有支点），外部评审指出后改回。
    # 唇边贴在打印床上，是最先打的两道线；槽底在内壁和唇边之间搭桥（约 6 mm），FDM 没问题。
    # 原来的问题是外棱 C1.0 把唇边削成刀口，所以外棱倒角改成 C0.3（只防象脚）。
    if not p.get("NO_RING"):
        b = b.cut(_ring(p["RING_RI"] - p["CLR"], p["RING_RO"] + p["CLR"], F - p["RING_T"], F + 1))
    # 刻度：直接刻在金属环内侧的外端面上（深 0.6）。每 5° 一格，每 15° 长格，每 60°（辐条/螺栓）一个三角
    for k in range(72):
        ang = 5 * k
        if ang % 60 == 0:
            t = tri_prism(0, 0, 3.2, 0.25, False, F - 0.6, F + 1).rotate((0, 0, 0), (0, 0, 1), -90).translate((p["RING_RI"] - 3.1, 0, 0))
        else:
            ro = p["RING_RI"] - 1.2
            r0 = ro - 3.4 if ang % 15 == 0 else ro - 2.0
            t = box(r0, ro, -0.35, 0.35, F - 0.6, F + 1)
        b = b.cut(t.rotate((0, 0, 0), (0, 0, 1), ang))
    # 轮毂：3 × M2 + 沉孔、中心孔、电机侧让位
    # 径向长孔：孔圆直径 Ø11.2 … Ø14.4 都能装（V2 实装过的是 Ø12.4），不用量转子
    # 12-17 按灯哥官方动量轮倒立摆的飞轮改（reference_DengFOC_github/wheel_main_fit_2204）：
    # 官方：电机侧有一个 Ø28 × 2.75 的轮毂凸台整面贴住转子顶面，中间 Ø10.5 让开凸台，螺丝孔是**圆孔** Ø2.5
    #       （不是长孔），轮毂总厚约 6 mm，螺丝 M2×6（商家 2208 套件里指针也是 3 × M2×6 拧在转子顶面）。
    # 我们：①电机侧加 Ø25 × 2 凸台（HUB_BOSS），轮毂总厚 4 → 6 mm，刚度约 3 倍，整面贴转子；
    #       ②3 × M2 改成 r = 6.2（Ø12.4，V2 实装过）的圆孔 Ø2.4，FDM 打出来略紧，靠 3 颗螺丝自己对中；
    #       ③中间 Ø8.4（12-18 前是 Ø9.4）让开转子凸台（约 Ø8 × ≤ 2，V2 的 Ø8 装过），不靠它顶着；沉孔 Ø4.4 × 3.25，压紧厚度 2.75 mm，用 M2×6（= 官方）。
    hb = HUB_BOSS
    boss = circ_xy(0, 0, HUB_BOSS_R, -hb, 0.01)
    boss = boss.cut(rev_z([(HUB_BOSS_R - 0.8, -hb - 0.01), (HUB_BOSS_R + 0.01, -hb - 0.01), (HUB_BOSS_R + 0.01, -hb + 0.8)]))
    b = b.union(boss)
    for k in range(3):
        a = math.radians(120 * k)
        x, y = BOLT_HUB_R * math.cos(a), BOLT_HUB_R * math.sin(a)
        b = b.cut(circ_xy(x, y, 1.2, -hb - 1, F + 1))
        b = b.cut(circ_xy(x, y, 2.2, F - CB_DEPTH, F + 1))
    b = b.cut(circ_xy(0, 0, 1.5, -hb - 1, F + 1))
    b = b.cut(circ_xy(0, 0, HUB_RELIEF_R, -hb - 1, 0.2))
    # M4 孔：底孔 Ø3.3 攻丝，穿通（精简版无环飞轮没有这 6 个孔）
    for k in range(0 if p.get("NO_RING") else 6):
        a = math.radians(60 * k)
        b = b.cut(circ_xy(p["BOLT_R"] * math.cos(a), p["BOLT_R"] * math.sin(a), p["BOLT_D_TAP"] / 2, p["RIM_Z0"] - 1, F + 1))
    # 外缘倒角（用旋转切，比选边稳）：外端面外棱 C1.0，背面外棱、内棱 C0.8
    R, Z0, ri = p["R_OUT"], p["RIM_Z0"], p["RIM_RI"]
    b = b.cut(rev_z([(R - 0.3, F + 0.01), (R + 0.01, F + 0.01), (R + 0.01, F - 0.3)]))   # 外端面外棱 C0.3
    b = b.cut(rev_z([(R - CH, Z0 - 0.01), (R + 0.01, Z0 - 0.01), (R + 0.01, Z0 + CH)]))
    b = b.cut(rev_z([(ri - 0.01, Z0 - 0.01), (ri + CH, Z0 - 0.01), (ri - 0.01, Z0 + CH)]))
    # 外圆周一道装饰细槽（0.8 宽 × 0.5 深），z = −2.5
    b = b.cut(_ring(p["R_OUT"] - 0.5, p["R_OUT"] + 1, -2.9, -2.1))
    b = b.cut(_ring(p["R_OUT"] - 0.5, p["R_OUT"] + 1, -0.4, 0.4))
    # 轮毂外端面的方向标记：一个小三角（深 0.6），在 60° 那根辐条上、尖朝外，对准 60° 的螺栓
    mark = tri_prism(0, 0, 3.0, 0.3, True, F - 0.6, F + 1).rotate((0, 0, 0), (0, 0, 1), -90).translate((8.3, 0, 0))
    b = b.cut(mark.rotate((0, 0, 0), (0, 0, 1), 60))
    return b


def _rslot(r0, r1, rad, z0, z1):
    """沿 +X 的径向长孔，两端圆心在 r0、r1，半宽 rad。"""
    w = cq.Workplane("XY", origin=(0, 0, z0)).center((r0 + r1) / 2, 0).slot2D(r1 - r0 + 2 * rad, 2 * rad).extrude(z1 - z0)
    return w


def metal_ring(p=P):
    """金属环：外 Ø117、内 Ø100、厚 1.0，6 × Ø4.4 孔在 r = 55。"""
    F = p["F"]
    r = _ring(p["RING_RI"], p["RING_RO"], F - p["RING_T"], F)
    for k in range(6):
        a = math.radians(60 * k)
        r = r.cut(circ_xy(p["BOLT_R"] * math.cos(a), p["BOLT_R"] * math.sin(a), p["BOLT_D_CLR"] / 2, F - 2, F + 1))
    return r


def metal_ring_2d(p=P):
    """（旧）金属环顶面。12-19 起不要再用它导 DXF：cq 的 DXF 导出把小孔的 Y 写进了 Z（孔心全在 Y = 0），
    激光店按 XY 读会孔位重叠。DXF 改用 write_ring_dxf。"""
    return metal_ring(p).faces(">Z").translate((0, 0, -p["F"]))


def write_ring_dxf(p, path):
    """激光切割 DXF：直接写 XY 平面上的 8 个圆（外圆、内圆、6 个孔），单位 mm，Z 全 0，写完回读检查。"""
    import ezdxf
    doc = ezdxf.new("R2010", units=4)
    msp = doc.modelspace()
    msp.add_circle((0, 0), p["RING_RO"])
    msp.add_circle((0, 0), p["RING_RI"])
    holes = []
    for k in range(6):
        a = math.radians(60 * k)
        c = (round(p["BOLT_R"] * math.cos(a), 4), round(p["BOLT_R"] * math.sin(a), 4))
        holes.append(c)
        msp.add_circle(c, p["BOLT_D_CLR"] / 2)
    doc.saveas(path)
    # 回读：8 个圆、Z = 0、孔心在分度圆上、相邻 60°、孔离内外圆都留边
    cs = list(ezdxf.readfile(path).modelspace().query("CIRCLE"))
    assert len(cs) == 8
    small = [c for c in cs if c.dxf.radius < 5]
    assert len(small) == 6
    for c in cs:
        assert abs(c.dxf.center.z) < 1e-9 and tuple(c.dxf.extrusion) == (0, 0, 1)
    for c in small:
        r = math.hypot(c.dxf.center.x, c.dxf.center.y)
        assert abs(r - p["BOLT_R"]) < 1e-3
        assert r - c.dxf.radius - p["RING_RI"] > 0.5 and p["RING_RO"] - r - c.dxf.radius > 0.5
    angs = sorted(math.degrees(math.atan2(c.dxf.center.y, c.dxf.center.x)) % 360 for c in small)
    assert all(abs((angs[i + 1] - angs[i]) - 60) < 1e-3 for i in range(5))
    edge = min(p["BOLT_R"] - p["BOLT_D_CLR"] / 2 - p["RING_RI"], p["RING_RO"] - p["BOLT_R"] - p["BOLT_D_CLR"] / 2)
    return edge


if __name__ == "__main__":
    b, m = body(), metal_ring()
    for n, s, rho in [("body", b, 1.2), ("metal(brass)", m, 8.5)]:
        v = s.val().Volume() / 1000
        print(n, "vol cm3", round(v, 2), "mass g", round(v * rho, 1), "bbox", s.val().BoundingBox().zmin, s.val().BoundingBox().zmax)
