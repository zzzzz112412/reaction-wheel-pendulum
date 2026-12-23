"""精简版整机（12-22）：在现版三模式总装（整机/build_full.py）上做减法，再重跑同一套干涉检查。

去掉：黄铜环和它的螺栓、电子舱（底壳、顶盖、视窗）、急停（驱动座盖上的塔和蘑菇头）、拖链（固定段、连接块和螺钉）、
      两个限位开关（支架、开关、滚轮、凸轮）、两个油压缓冲器和撞击钉。
换掉：飞轮 → Ø100 全打印无环版（飞轮_v4 P100N，轮缘背面到 z −8 = V2 包络）；
      驱动座盖 → 没有急停塔的平盖；V4 主板 → 放在 V4 托板上（托板 4 个柱子改 Ø1.6 底孔，M2×6 直接拧）。
保留：拖链连接块改作线束挂块（线束在它的两条 M3 长槽上扎带固定，从皮带上方跨过去，落到桌面操作者一侧）；
      缓冲座只当端头挡块用（小车后伸臂端面在 x = ±160 顶墙），刻度尺用来开机对中。

运行：  xvfb-run -a python3 build_lean.py   （约 10–15 分钟）
输出：  STL/（精简版新零件）、_mesh/（渲染用）、精简版_干涉检查.md
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(CAD, "整机"))
for sub in ("v4", "rail", os.path.join("v3", "电子舱")):
    sys.path.insert(0, os.path.join(CAD, sub))

import cadquery as cq  # noqa: E402
import trimesh  # noqa: E402

import build_full as BF  # noqa: E402
import common as C  # noqa: E402
import flywheel_v4 as FW  # noqa: E402
import rail_v1 as R  # noqa: E402
import v3_port as V3  # noqa: E402

BF.MESH = os.path.join(HERE, "_mesh")
STL = os.path.join(HERE, "STL")

FLYWHEEL = dict(FW.P100N, RIM_Z0=-8.0)   # 45.6 g，I = 8.23e-5 kg·m²（01_Docs/calc/lean_study.py 用的就是这个实体）
TRAY_CX, TRAY_CZ = -80.0, -55.0           # 和 v3_port.v4tray_v3 一样
M2_PILOT_R = 0.8                         # Ø1.6：M2×6 直接拧进 PETG（和现版电子舱板柱同一个孔）
BOARD_TOP = 15.0                         # V4 板上元件最高（电解电容、接插件）按 15 mm 包络
BOARD_BOT = 3.0                          # 板下面焊点 / 元件 3 mm（柱高 5，留 2）

REMOVE = ["黄铜环", "飞轮螺栓", "电子舱底壳", "电子舱顶盖", "电子舱视窗", "V4主板",
          "开关支架+X", "开关支架-X", "限位开关+X", "限位开关-X", "开关滚轮+X", "开关滚轮-X",
          "撞击钉+X", "撞击钉-X", "缓冲器+X", "缓冲器-X", "急停蘑菇头",
          "限位凸轮+X", "限位凸轮-X", "拖链固定段"]


def tray_lean():
    """V4 托板：几何同 v3_port.v4tray_v3，只把 4 个柱子的 Ø2.1（M2.5 自攻）改成 Ø1.6（M2×6）。"""
    t = V3.v4tray_v3()
    cx, cz, YP = TRAY_CX, TRAY_CZ, C.YP
    for dx in (-23, 23):
        for dz in (-23, 23):
            # 先把原来的 Ø2.1 孔填回去，再打 Ø1.6
            t = t.union(V3.cyl_y(cx + dx, cz + dz, 1.06, YP + 3, YP + 8))
            t = t.cut(V3.cyl_y(cx + dx, cz + dz, M2_PILOT_R, YP + 1, YP + 9))
    return t.union(_cap_rings())


# 第 4 轮（Codex PR 27）：V4 电源线松脱时 V4 只剩自己的 C15，飞轮制动会把它充高 → 小车上 V4 旁边再放一颗 3300 µF / 35 V，
# 经两个 WAGO 221-413 并在 V4 电源进线上（进线、电容腿、去 V4 端子各一孔）。电容横躺在托板后沿下面两个打印圆环里
# （从 −X 端推进去，扎带绑住），引脚朝 +X。位置避开对中尺、轴承座、转接板（静态检查 + 全行程扫描）。
CAP_CART_X = (-110.0, -75.0)
CAP_CART_YZ = (-40.5, -88.0)       # 第 4 轮扫描：圆环顶面 Z −77.5，让开 −X 挡块（Z −76…−57）
CAP_D = 18.0
RING_X = (-106.0, -80.0)


def cap_cart():
    """小车电容的点收包络（Dot：要把引脚、WAGO、扎带、弯线都算进全行程扫描）：
    电容本体 Ø18 × 35；两圆环之间一道扎带（Ø21 × 3）；+X 端引脚 + 两个 WAGO 221-413（并排扎在一起 18.9 × 17 × 18.6）
    + 弯线余量，按 X −75…−50 的方块算。"""
    y, z = CAP_CART_YZ
    body = cq.Workplane("YZ", origin=(CAP_CART_X[0], y, z)).circle(CAP_D / 2).extrude(CAP_CART_X[1] - CAP_CART_X[0])
    tie = cq.Workplane("YZ", origin=(-94.5, y, z)).circle(10.5).extrude(3.0)
    wago = C.box(CAP_CART_X[1], -50.0, y - 9.0, y + 9.0, z - 10.0, z + 9.5)
    return body.union(tie).union(wago)


def _cap_rings():
    y, z = CAP_CART_YZ
    r = None
    for x in RING_X:
        ring = C.box(x - 2.5, x + 2.5, y - 12.5, C.YP + 0.6, z - 12.5, -77.5)   # 顶面并进托板底面（YP），Z 上沿 −77.5
        ring = ring.cut(cq.Workplane("YZ", origin=(x - 3, y, z)).circle(CAP_D / 2 + 0.3).extrude(6))
        # 扎带口：圆环底部开 3 × 2 的槽
        ring = ring.cut(C.box(x - 3, x + 3, y - 13, y - 9.6, z - 1.5, z + 1.5))
        r = ring if r is None else r.union(ring)
    return r


# 12-22 用户：外形要更帅 → V4 主板加一个打印罩子（不加采购：用托板原来那 2 颗 M5 固定，M5×10 换成清单里已有的 M5×12）。
# 桥形：两头是脚（站在托板两端 Z −52…−32 那条宽带上，压在 M5 头下面），顶上一块盖板盖住板子；前后和两侧中间敞开，
# V4 的接插件不管朝哪边都能出线（V4 接插件位置没有公布尺寸，所以不做定位开口）。盖板上两个 Ø6 孔对着 M5，内六角从上面插进去拧。
COVER_GAP = 2.0          # 板上元件最高处到盖板底
COVER_T = 3.0
COVER_X = (-121.0, -37.0)
COVER_Z = (-86.0, -24.0)
SCREW_X = (TRAY_CX - 32.0, TRAY_CX + 32.0)   # 托板的 2 个 M5 孔（v3_port.v4tray_v3）
SCREW_Z = -42.0


def v4_cover():
    y_floor = C.YP + 3.0                                      # 托板上表面
    y_top0 = C.YP + 8.0 + 1.6 + BOARD_TOP + COVER_GAP         # 盖板底面
    lid = C.box(COVER_X[0], COVER_X[1], y_top0, y_top0 + COVER_T, COVER_Z[0], COVER_Z[1])
    s = lid.edges("|Y").chamfer(4.0).faces(">Y").edges().chamfer(1.2)
    # 两端是实心立柱（不是悬臂脚）：倒着打印（盖板贴床）时柱子从盖板一路长上去，没有悬空面（Codex 12-22）。
    # M5 杯头（Ø8.5 × 5）沉在 Ø9.6 沉孔里，沉孔底 3.6 mm 厚压在托板上（M5×12 − 3.6 − 托板 3 = 伸入槽 5.4，和全机其他 M5 一样，Dot 12-22）；沉孔顶是 Ø9.6 的小搭桥，PETG 直接过。
    for sx, sign in ((SCREW_X[0], -1), (SCREW_X[1], +1)):
        x0, x1 = (sx - 8.0, sx + 6.0) if sign < 0 else (sx - 6.0, sx + 8.0)
        s = s.union(C.box(x0, x1, y_floor, y_top0 + 0.01, -52.0, -32.0))
    for sx in SCREW_X:   # M5 过孔 + 沉孔（从盖板顶面一直到压紧面）
        s = s.cut(cq.Workplane("XZ", origin=(0, y_floor - 1, 0)).center(sx, SCREW_Z).circle(2.75)
                  .extrude(-(y_top0 + COVER_T + 2 - y_floor)))
        s = s.cut(cq.Workplane("XZ", origin=(0, y_floor + 3.6, 0)).center(sx, SCREW_Z).circle(4.8)
                  .extrude(-(y_top0 + COVER_T + 2 - y_floor - 3.6)))
    # 盖板 7 条斜向散热槽（和驱动座盖一个语言）
    for k in range(7):
        x = -102.0 + k * 8.0
        slot = cq.Workplane("XZ", origin=(0, y_top0 - 1, 0)).center(x, -55.0).rect(3.0, 26.0).extrude(-(COVER_T + 2))
        s = s.cut(slot.rotate((x, 0, -55.0), (x, 1, -55.0), 20))
    return s


def board_env():
    """V4 板包络：50 × 50，孔距 46，板面在柱顶 YP + 8。"""
    y0 = C.YP + 8.0
    top = C.box(TRAY_CX - 25, TRAY_CX + 25, y0, y0 + 1.6 + BOARD_TOP, TRAY_CZ - 25, TRAY_CZ + 25)
    # 板下面的焊点 / 元件只算在 4 根柱子围起来的里面（柱子 Ø6 在 ±23）
    return top.union(C.box(TRAY_CX - 19, TRAY_CX + 19, y0 - BOARD_BOT, y0 + 0.01, TRAY_CZ - 19, TRAY_CZ + 19))


# 驱动盒（12-22 第 2 轮，Dot 评审）：现版盒内净空 85.2 × 33.2 × 29.6 放不下常见单路驱动底板（42 × 35 × 10，Tinkersphere 公布值），
# 精简版把盒子往操作者一侧（−Z）加长 20：净空 Z 53.2。盒内按实物外形排（LAYOUT，静态检查里当零件查）：
#   WAGO 221-415 × 2 叠放（公布外形 18.6 × 30.6 × 8.5），PC817 光耦模块（12-23：33 × 16.5，两头卧式插座各留 8）平放在最上面
#   驱动底板 43 × 43（12-23 按淘宝实物方板；含 TMC2209 模块和散热片按 24 高包络）
#   3300 µF / 35 V 电解按 Ø18 × 35 包络沿 X 横躺在底板 −Z 一侧，脚朝 +X，引脚折弯另留 4.8
# 拖链耳没用了，切掉；−X 面原来的拖链进线口留着当小车线束出口。
DRV_Z_BOX_LEAN = (-186.0, -112.0)   # 12-23：按实物 43 × 43 底板再加长 16（净空 Z 69.2）；底板 +Z 边让开 +X 耳座 M5 的扳手通道（到 Z −118.6）
DRV_BOX_Y_LEAN = (R.TABLE_Y, -44.0)      # 第 3 轮：加高 6（净空 35.6），光耦模块叠在 WAGO 上面
IN_X = (R.DRV_X[0] + 2.4, R.DRV_X[1] - 2.4)
IN_Z = (DRV_Z_BOX_LEAN[0] + 2.4, DRV_Z_BOX_LEAN[1] - 2.4)
FLOOR_Y = R.TABLE_Y + 2.4
LAYOUT = {   # 名字: (X 范围, Y 高度, Z 范围)
    "WAGO221-415叠2": ((219.5, 238.1), 2 * 8.5, (-157.0, -126.4)),
    # 12-23 采购：选定 BIFRC 单路模块 33 × 16.5，两端卧式白色插座 → 板 + 两头插头和出线各留 8，高按 13
    "光耦模块": ((220.3, 236.8), 2 * 8.5 + 13.0, (-164.6, -115.6)),
    # 12-23 采购：淘宝常见 “STEPPER Drivers Modular” 方板 42 × 42 / 42.7 × 42.7 → 按 43 × 43 留位（含模块和散热片 24 高）
    "驱动底板": ((248.0, 291.0), 24.0, (-162.0, -119.0)),
    # 电容沿 X 横躺在 WAGO 叠的 −Z 一侧（Dot 12-23：腿要短距离直接进 WAGO，不跨过底板）：35 长 + 引脚折弯 4.8，脚朝 −X，
    # 两腿折向 +Z 进 WAGO 朝 −Z 的进线口（腿长 ≥ 25 mm，BOM P9L）；“电容引脚”是腿的走线包络
    "电容Ø18x35": ((219.0, 258.8), 18.0, (-183.0, -165.0)),
    "电容引脚": ((219.0, 224.0), 17.0, (-164.9, -157.1)),
}
RIB_H = 3.0


def _with_lean_box(fn):
    old = (R.DRV_Z_BOX, R.LID_POSTS, R.DRV_BOX_Y)
    R.DRV_BOX_Y = DRV_BOX_Y_LEAN
    z0, z1 = DRV_Z_BOX_LEAN
    R.DRV_Z_BOX = DRV_Z_BOX_LEAN
    R.LID_POSTS = [(R.DRV_X[0] + 5, z0 + 5), (R.DRV_X[0] + 5, z1 - 5), (R.DRV_X[1] - 5, z0 + 5), (R.DRV_X[1] - 5, z1 - 5)]
    try:
        return fn()
    finally:
        R.DRV_Z_BOX, R.LID_POSTS, R.DRV_BOX_Y = old


def drive_seat_lean():
    def make():
        s = R.drive_seat()
        s = s.cut(R.box((R.DRV_X[0] - 1, R.DRV_X[0] + 6), (R.TABLE_Y - 1, R.TABLE_Y + 40), (R.CHAIN_Z_FIX - 10, DRV_Z_BOX_LEAN[0])))
        # 盒底定位筋 3 高：底板四边、电容两侧（放进去不会滑，不用胶不用螺丝；盖子不压东西）
        (bx0, bx1), _, (bz0, bz1) = LAYOUT["驱动底板"]
        for xa, xb, za, zb in ((bx0 - 2.5, bx0 - 0.5, bz0, bz1), (bx1 + 0.5, bx1 + 2.0, bz0 + 8, bz1 - 8),
                               (bx0 + 8, bx1 - 8, bz0 - 2.0, bz0 - 0.5), (bx0 + 8, bx1 - 8, bz1 + 0.5, bz1 + 2.0)):
            s = s.union(R.box((xa, xb), (FLOOR_Y - 0.5, FLOOR_Y + RIB_H), (za, zb)))
        (cx0, cx1), _, (cz0, cz1) = LAYOUT["电容Ø18x35"]
        s = s.union(R.box((cx1 + 0.5, cx1 + 1.5), (FLOOR_Y - 0.5, FLOOR_Y + RIB_H + 3), (cz0 + 3, cz1 - 3)))   # 电容 +X 端挡筋（脚在 −X 端）
        s = s.union(R.box((cx0 + 7, cx1 - 2), (FLOOR_Y - 0.5, FLOOR_Y + RIB_H), (cz1 + 0.5, cz1 + 1.5)))       # 电容 +Z 侧挡筋（−Z 侧是盒壁）
        s = s.cut(R.drive_seat_tool_paths())   # 筋加在扳手通道切完之后，再切一次，保证通道里没有实体
        return s
    return _with_lean_box(make)


def box_contents():
    out = {k: R.box(x, (FLOOR_Y, FLOOR_Y + h), z) for k, (x, h, z) in LAYOUT.items() if k != "光耦模块"}
    x, h, z = LAYOUT["光耦模块"]
    out["光耦模块"] = R.box(x, (FLOOR_Y + 2 * 8.5 + 0.5, FLOOR_Y + h), z)
    return out


def lid_lean():
    return _with_lean_box(_lid_lean)


def _lid_lean():
    """驱动座盖：现版 drive_lid 去掉急停塔和塔下的方口，其余（4 个 M3 孔、7 条散热槽）不变。"""
    lid = R.box(R.DRV_X, (R.DRV_BOX_Y[1], R.DRV_BOX_Y[1] + 3.0), R.DRV_Z_BOX)
    lid = R.chamfer_all(lid, 1.2)
    for x, z in R.LID_POSTS:
        lid = lid.cut(R.cyl_y(x, z, R.DRV_BOX_Y[1] - 1, R.DRV_BOX_Y[1] + 4, R.M3_CL))
    for i in range(7):
        x = R.DRV_X[0] + 22 + i * 7
        lid = lid.cut(R.box((x, x + 3), (R.DRV_BOX_Y[1] - 1, R.DRV_BOX_Y[1] + 4), (R.DRV_Z_BOX[0] + 10, R.DRV_Z_BOX[1] - 10)))
    return lid


def centring_gauge():
    """对中尺（装配工具，打 1 个）：160 mm 长的方条。放在 2040 顶面、−X 挡块墙面和小车后伸臂 −X 端面之间，
    把小车轻轻推到顶住它 = 小车在 x = 0（挡块墙面在 x = −160 时后伸臂端面才碰墙，所以尺长正好是 STOP_X）。
    之后拿掉尺子再 HOME。截面 12 × 19.5，底面贴 2040 顶面，中心对着撞击轴线（Y −48.5, Z −67.5）。"""
    x1 = R.ARM_X[0]
    x0 = x1 - R.STOP_X
    g = R.box((x0, x1), (R.BASE_Y[1], R.DAMP_Y + 6.0), (R.DAMP_Z - 6.0, R.DAMP_Z + 6.0))
    g = R.chamfer_all(g, 0.6)
    # 顶面刻 “0 ← 160 →” 不必要；中间开一个 Ø6 指孔方便拿
    g = g.cut(R.cyl_z((x0 + x1) / 2, R.BASE_Y[1] + 12.0, R.DAMP_Z - 7, R.DAMP_Z + 7, 6.0))
    return g


def build():
    BF.build()
    P = BF.PARTS
    for n in REMOVE:
        P.pop(n)
    fw_place = lambda s: s.translate((0, C.L_ARM, C.Z_ROTOR_TOP + FW.HUB_BOSS))
    P["飞轮"]["shape"] = fw_place(FW.body(FLYWHEEL))
    P["驱动座"]["shape"] = drive_seat_lean()
    P["驱动座盖"]["shape"] = lid_lean()
    for k, shp in box_contents().items():
        BF.add(k, shp, "fixed", "pcb")
        BF.MATED.add(frozenset(("驱动座", k)))
    BF.add("V4托板", tray_lean(), "cart", "resin")
    BF.add("V4主板", board_env(), "cart", "pcb")
    BF.add("电容Ø18x35(小车)", cap_cart(), "cart", "pcb")
    BF.MATED.add(frozenset(("V4托板", "电容Ø18x35(小车)")))
    BF.add("V4罩", v4_cover(), "cart", "resin")
    BF.MATED.add(frozenset(("V4罩", "V4托板")))
    BF.add("对中尺", centring_gauge(), "tool", "resin")   # 只在静态检查里（小车 x = 0 时放在 −X 挡块和后伸臂之间）
    BF.MATED |= {frozenset(p) for p in [("V4托板", "2020小车段"), ("V4托板", "V4主板"),
                                             ("对中尺", "2040导轨座"), ("对中尺", "缓冲座-X"), ("对中尺", "滑块转接板")]}
    BF.DESIGNED_OVERLAP.pop(frozenset(("2040导轨座", "限位凸轮+X")), None)
    BF.DESIGNED_OVERLAP.pop(frozenset(("2040导轨座", "限位凸轮-X")), None)


def export_parts():
    os.makedirs(STL, exist_ok=True)
    for name, shape in (("飞轮_D100_无环", FW.body(FLYWHEEL)), ("驱动座盖_无急停", lid_lean()), ("V4托板_M2", tray_lean()),
                        ("对中尺", centring_gauge()), ("驱动座_精简", drive_seat_lean()), ("V4罩", v4_cover())):
        cq.exporters.export(shape, os.path.join(STL, name + ".stl"), tolerance=0.01, angularTolerance=0.035)
        s = shape.val()
        print(f"{name}: {s.Volume() * 1.27e-3:.1f} g（PETG），实体数 {len(shape.solids().vals())}")


def main():
    export_parts()
    build()
    M = BF.meshes()
    bad, solids = BF.static_check()
    best = BF.sweep(M)
    rows = sorted(best.items(), key=lambda kv: kv[1][0])
    worst = [(a, b, d, w) for (a, b), (d, w) in rows if d < 1.0]
    lines = ["# 精简版整机干涉检查（build_lean.py 自动生成）", "",
             f"零件 {len(BF.PARTS)} 个（现版总装减去 {len(REMOVE)} 个，加 V4 托板、板包络和驱动盒里三件实物外形（驱动底板、WAGO 叠、3300 µF 电容 ×2），飞轮换 Ø100 无环、驱动座换加长盒、盖换平盖；拖链连接块留作线束挂块）。",
             "扫描和现版同一套：小车 −155…+155 每 10 mm + 两端 148…160，摆每 10° 一圈；运动件对每个非配合零件分别算最小距离。", "",
             "## 静态检查（x = 0，所有零件之间的实体重叠 > 0.5 mm³ 或超出设计过盈上限）", ""]
    lines += [f"- ❌ {a} ↔ {b}：{v:.2f} mm³{'（配合件）' if m is True else ''}" for a, b, v, m in bad] or ["- 无"]
    lines += ["", "## 打印件都是一个连通实体", ""]
    lines += [f"- ❌ {n}：{k} 块" for n, k in solids] or ["- 是"]
    lines += ["", "## 运动件最小间隙（最近的 25 对）", "", "| 运动件 | 对方 | 最小间隙 mm | 位置 |", "|---|---|---|---|"]
    for (a, b), (d, w) in rows[:25]:
        lines.append(f"| {a} | {b} | {d:.2f} | {w} |")
    lines += ["", f"间隙 < 1 mm 的对：{len(worst)}。设计值、和现版报告相同的：摆臂 ↔ 轴承 0.5（毂凸台只压内圈）、"
              "滑块转接板 ↔ 缓冲座 0.1（x = ±159.9，硬止挡前 0.1 mm；±160 贴墙单独按重叠体积判）。"]
    # 和现版报告里一样的两处设计间隙：摆臂毂凸台只压轴承内圈，和外圈之间 0.5；x = ±159.9 是硬止挡前 0.1 mm
    designed = lambda a, b, d, w: (frozenset((a, b)) == frozenset(("摆臂", "轴承")) and d >= 0.45) or (
        a == "滑块转接板" and b.startswith("缓冲座") and "159.9" in w and d >= 0.05)
    ok = not bad and not solids and all(d >= 0.5 or "贴墙" in b or designed(a, b, d, w) for a, b, d, w in worst)
    lines += ["", f"结论：{'无非预期接触' if ok else '有问题，见上'}。"]
    open(os.path.join(HERE, "精简版_干涉检查.md"), "w", encoding="utf-8").write("\n".join(lines) + "\n")
    json.dump({"ok": ok, "bad": len(bad), "solids": len(solids), "min": rows[0][1][0]},
              open(os.path.join(HERE, "lean_check.json"), "w"))
    print("\n".join(lines))


if __name__ == "__main__":
    main()
