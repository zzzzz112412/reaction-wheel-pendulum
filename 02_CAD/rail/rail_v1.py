"""
导轨小车（三模式飞轮摆）的打印件和总装包络。CadQuery 2.x。

运行:  python rail_v1.py        → STL/、导轨_总装_v1.step，并做全行程干涉检查
坐标系同 V3（02_CAD/v3/api_scripts/j_parts.cs）：原点在臂毂内端面的轴心，
X 沿桌沿，Y 向上，Z 指向摆臂（向外）。单位 mm。所有接口尺寸见 01_Docs/Rail_Interface.md。

打印件（黑色 PETG，FDM，不缩放）：
  小车转接板   MGN12H 滑块 → 2020 小车段，带后伸臂、皮带夹、拖链连接片
  驱动座       42 步进（轴朝下）+ 20 齿带轮 + 电控盒（TMC2209、保险丝座、DC 座）+ 拖链固定端
  驱动座盖     电控盒盖
  惰轮座       20 齿光面惰轮，安装孔开长槽用来张紧皮带
  缓冲座 ×2    硬止挡墙 + SMC RB0806 油压缓冲器（12-19 第 2 轮：替换没有吸能数据的橡胶柱）
  限位凸轮 ×2  导轨两端前面，压小车上的限位开关滚轮（30° 斜面 + 平台，安装耳在滚轮扫掠区外）
  开关支架 ×2  装在小车转接板下面，带一段 PETG 弹片和限挠挡
  皮带压板     带齿，一块压住开口带的两个带头（3 × M3×10，螺钉在带宽下面）
  拖链连接块   拖链移动端，可拆（先夹带再装），2 × M3×20 挂在后伸臂下面
  惰轮隔套 ×2  两只 F625ZZ 法兰轴承当惰轮，隔套把它们垫到带的高度
  小车锁块     模式 A 时把小车机械锁死（可选）
"""
from __future__ import annotations

import os
import math
import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------------------------------------------------------- 接口尺寸
TABLE_Y = -82.0                 # 桌面
BASE_X = (-395.0, 305.0)        # 2040 × 700，平放
BASE_Y = (-82.0, -62.0)
BASE_Z = (-72.0, -32.0)         # 前面和桌沿平齐（Z −32）
SLOT_RAIL_Z = -42.0             # 顶面槽：导轨
SLOT_ACC_Z = -62.0              # 顶面槽：缓冲座、锁块
REAR_SLOT_Y = -72.0             # 后侧面槽中心（驱动座、惰轮座）
RAIL_X = (-295.0, 205.0)        # MGN12 × 500
RAIL_W, RAIL_H = 12.0, 8.0
CAR_X0 = -45.0                  # 小车中心（x = 0 时）= 原 V3 位置
CAR_L, CAR_W, CAR_TOP = 45.4, 27.0, -49.0   # MGN12H，顶面 = 导轨底 + 13
CAR_HOLE = 20.0                 # MGN12H 4 × M3，20 × 20
PAY_X = (-135.0, 45.0)          # 2020 × 180 小车段
PAY_Y = (-43.0, -23.0)
PAY_Z = (-52.0, -32.0)
TRAVEL = 150.0                  # 小车行程 ±150（软件 ±140）
# 小车 x（后伸臂端面算）上的三段保护。12-19 第 2 轮评审改：
#   开关动作 150 ± 2（开关在小车上，导轨端凸轮的真 30° 斜面把滚轮压上去，之后平台一直压着；滚轮横向位置按欧姆龙图）
#   油压缓冲器接触 154.2（SMC RB0806：行程 6、最大吸能 2.94 J、最大推力 245 N，有厂家数据；原来的 Ø10×8 橡胶柱没有）
#   硬止挡 160（缓冲器用掉 5.8 mm 行程时后伸臂端面顶到缓冲座的墙，缓冲器本身不顶死）
SW_NOM, STOP_X = 150.0, 160.0
HARD = STOP_X
DAMP_USE = 5.8                  # RB0806 行程 6，只用 5.8
DAMP_CONTACT = STOP_X - DAMP_USE   # 154.2
BUMP_X = DAMP_CONTACT
STRIKE_H = 1.65                 # 撞击面：后伸臂端面上一颗 M3×8 圆头内六角（ISO 7380 头高 1.65、Ø5.7；12-21 统一螺丝：和飞轮铜环同一种）
DAMP_PROUD = DAMP_USE - STRIKE_H   # 4.15：缓冲器顶杆伸出墙面多少（装配用打印的定位规）
DAMP_Y, DAMP_Z = -48.5, -67.5   # 缓冲器轴线（对着后伸臂端面；Z ≤ −60.3 让开小车上轴承座的下沿）
DAMP_ROD_EXT = 13.4             # RB0806：LL 46.8 − 螺纹本体 L 33.4（顶杆伸出本体的长度，MISUMI 数据）
DAMP_BODY_L = 33.4
BELT_Y = (-61.0, -55.0)         # GT2 6 mm 带
BELT_Z_NEAR, BELT_Z_FAR = -80.0, -92.73
PULLEY_Z = (BELT_Z_NEAR + BELT_Z_FAR) / 2   # −86.37，20 齿节圆 12.73
MOTOR_X, IDLER_X = 236.0, -320.0
# 12-19 第 2 轮：惰轮改成两只 F625ZZ 法兰轴承背靠背（标准件：5 × 16 × 5，法兰 Ø18 × 1），宽 10，带走在 Ø16 外圈上。
# 惰轮中心往后挪，让靠近那条带（小车夹的那条）两头都在 Z −80，带是直的；回程带在惰轮端到 −97.4（只是斜 0.5°）。
IDLER_R = 8.0
IDLER_Z = BELT_Z_NEAR - (IDLER_R + 0.69)     # −88.69（0.69 = 带厚 1.38 的一半）
IDLER_FAR = IDLER_Z - (IDLER_R + 0.69)       # −97.38
IDLER_Y = (-63.0, -53.0)                     # 两只轴承叠起来 10 mm，中心 = 带中心 −58
MOTOR_FACE_Y = -50.0            # 电机安装面（轴朝下）
# 第 4 轮收口（Codex PR 25 第 3 条）：10×10 R18 对 7 芯线太急。改 10×15、R38（中心线半径）：
# 线贴内壁时自身中心线半径 = 38 − (10 − 外径)/2，外径 5 → 35.5；BOM R10 要求动态最小弯曲半径 ≤ 35。两条直段中心距 = 2R = 76。
CHAIN_R = 38.0
CHAIN_Z_MOVE = -108.0
CHAIN_Z_FIX = CHAIN_Z_MOVE - 2 * CHAIN_R      # −184，定端在驱动座 −X 面伸出的拖链耳上
CHAIN_W, CHAIN_H = 20.0, 13.5   # 10×15 拖链外形（侧躺后 20 在 Y，13.5 在 Z）
CHAIN_L = 550.0                 # 拖链长度（买 1 m 截取）
CHAIN_ENTRY_Z = (-140.0, -132.0)  # 驱动座 −X 面进线口（线从拖链端头沿拖链耳走过来）

# 小车转接板
PL_X = (-84.0, -6.0)
PL_Z = (-56.0, -28.0)
PL_Y = (CAR_TOP, PAY_Y[0])      # −49 … −43，6 mm
ARM_X = (-30.0, -6.0)
EAR_EXTRA = 0.6
PL_EARS_X = ((-124.0, -112.0), (28.0, 40.0))   # 12-19：转接板加长段 + 立耳（电子舱 X ≥ −109.4，轴承座 X ≤ 26）
ARM_Z = (-115.0, -56.0)
ARM_Y = (-52.0, -45.0)
# 皮带夹（12-19 第 2 轮）：后伸臂下面一块夹座，带背贴在夹座正面（Z −79.3），每个带头用一块带齿压板从后面压，
# 每块 2 × M3×12，螺钉都在带宽下面（Y −64.5），螺母从夹座底面推进螺母槽；带宽上面是一条 0.5 高的支点筋。
CLAMP_X = ARM_X                                 # 不比后伸臂宽：硬止挡时后伸臂端面先到
CLAMP_Y = (-69.0, ARM_Y[0] + 0.01)
CLAMP_FACE_Z = BELT_Z_NEAR + 0.7               # −79.3：带背
CLAMP_Z = (CLAMP_FACE_Z, -74.0)
BP_T = 4.0                                     # 压板厚
BP_FACE_Z = CLAMP_FACE_Z - 0.5                 # 压板齿顶面（支点筋高 0.5 → 压住 0.63 厚的带底布 0.13）
BP_SCREW_Y = -64.5
# 12-19 第 3 轮评审 P0-04：原来两块压板 4 颗螺钉，螺母槽之间只剩 0.30、最外一槽切穿侧壁 0.35，四条直线工具路径都被拖链耳挡住。
# 现在：一块压板压住两个带头（带头在 X −18 对接），3 × M3×10 在 X −26 / −18 / −10（槽壁 ≥ 1.15，槽间 2.3）；
# 拖链耳改成可拆的“拖链连接块”（2 × M3×20 从上面穿后伸臂拧进去），先夹带、后装连接块，压板后面 Z −83.8 往后没有东西挡。
BP_PLATES = ((-30.0, -6.0),)
BP_SCREWS = ((-26.0, -18.0, -10.0),)
BP_SCREW_LEN = 10.0                          # M3×10：头下 Z −83.8 → 末端 −73.8，过螺母顶 0.5，离 2040 后面（−72）1.8
TAB_Z = (-121.0, -101.0)                     # 第 3 轮：往下加长 6 mm 放连接块的 2 颗螺钉（Z −117.5）
TAB_SCREWS = ((-24.0, -117.5), (-12.0, -117.5))
TAB_Y = (CHAIN_W + TABLE_Y + 0.5, ARM_Y[0])  # −66.5 … −52
TAB_X = (-34.5, -1.5)                        # 12-19 第 2 轮：拖链连接处比后伸臂宽，螺钉沉孔放得下
TAB_CLAMP_T = 6.0                            # 拖链端头下面压 6 mm 厚的板：M3×14 + 平垫 + 螺母（端头 ≤ 4 mm 厚）

M3_CL, M3_TAP, M3_HEAD = 3.4, 2.5, 6.2
M5_CL, M5_HEAD = 5.5, 9.5
# 12-19 第 2 轮（紧固件尺寸链）：M5 拧进 2040 / 2020 槽里的 T 型螺母，统一按：槽口唇厚 ≤ 2.0、T 型螺母螺纹段厚 4、槽深 ≥ 6。
# 螺钉过了型材表面要伸进 5.0–5.8（啮合 ≥ 3 mm 且不顶槽底）→ M5×12 时头下零件厚 6.6。
M5_UNDER_HEAD = 6.6


def box(x, y, z):
    """轴对齐方块，x/y/z 是 (min, max)。"""
    return (cq.Workplane("XY")
            .box(x[1] - x[0], y[1] - y[0], z[1] - z[0], centered=False)
            .translate((x[0], y[0], z[0])))


def cyl_y(cx, cz, y0, y1, d):
    return cq.Workplane("XZ").circle(d / 2).extrude(-(y1 - y0)).translate((cx, y0, cz))


def cyl_z(cx, cy, z0, z1, d):
    return cq.Workplane("XY").circle(d / 2).extrude(z1 - z0).translate((cx, cy, z0))


def cyl_x(cy, cz, x0, x1, d):
    return cq.Workplane("YZ").circle(d / 2).extrude(x1 - x0).translate((x0, cy, cz))


def chamfer_all(shape, c=0.8):
    try:
        return shape.edges().chamfer(c)
    except Exception:
        return shape


# ---------------------------------------------------------------- 打印件
def carriage_plate():
    p = box(PL_X, PL_Y, PL_Z)
    p = p.union(box(ARM_X, ARM_Y, ARM_Z))
    p = p.union(box(CLAMP_X, CLAMP_Y, CLAMP_Z))
    p = p.union(box((ARM_X[0], ARM_X[1]), ARM_Y, (TAB_Z[0], ARM_Z[0] + 0.01)))   # 后伸臂往下接到 Z −121，连接块挂在它下面
    p = chamfer_all(p, 0.6)
    # 先倒主体外边，再加直壁定位键，避免根部内倒角跨出型材槽口。
    # 2020 底槽定位键 5.8 × 2
    p = p.union(box((PL_X[0] + 4, PL_X[1] - 4), (PL_Y[1], PL_Y[1] + 2.0), (-42 - 2.9, -42 + 2.9)))
    # MGN12H 4 × M3×6（从上面拧，沉头孔）。12-19 第 2 轮：头下板厚 2.6 → 3.0，螺钉进滑块 3.0（MGN12H 螺纹深 3.5，留 0.5 不顶底；
    # 3.0 = 1 d，钢件里够用）。
    for dx in (-CAR_HOLE / 2, CAR_HOLE / 2):
        for dz in (-CAR_HOLE / 2, CAR_HOLE / 2):
            x, z = CAR_X0 + dx, -42 + dz
            p = p.cut(cyl_y(x, z, PL_Y[0] - 1, PL_Y[1] + 3, M3_CL))
            p = p.cut(cyl_y(x, z, PL_Y[0] + 3.0, PL_Y[1] + 3, M3_HEAD))
    # 12-19（外部评审）：原来 2 × M5 从下面拧进 2020 底槽，但螺钉在导轨正上方，板装上滑块以后下面只剩 5 mm，拧不进去。
    # 改成：板沿 X 加长到 2020 两端没被占的地方（−X 端在电子舱外面，+X 端在轴承座外面），每端前后各一只 4 mm 立耳，
    # 共 4 × M5×10（立耳 4.6 厚，不用垫片）沿 Z 拧进 2020 前、后侧槽（Y −33）的 T 型螺母，从机器前面 / 背面都拧得到。
    # 装配顺序：先用 4 × M3×6 把板拧到滑块上（此时板上面是空的），再把 2020 放上去（底面定位键对槽），最后拧 4 × M5。
    for xe in PL_EARS_X:
        ext = (xe[0], PL_X[0] + 1) if xe[0] < PL_X[0] else (PL_X[1] - 1, xe[1])
        p = p.union(box(ext, PL_Y, PL_Z))                                        # 加长段，和主板同厚、连成一块
        for zf in ((PL_Z[0] - EAR_EXTRA, PAY_Z[0]), (PAY_Z[1], PL_Z[1] + EAR_EXTRA)):   # 后耳、前耳（第 4 轮收口：外侧各加厚 0.6 → 4.6，M5×10 伸入 5.4）
            ear = box(xe, (PL_Y[0], PAY_Y[1] - 4.0), zf)
            ear = ear.cut(cyl_z((xe[0] + xe[1]) / 2, PAY_Y[1] - 10.0, zf[0] - 1, zf[1] + 1, M5_CL))
            p = p.union(ear)
    # 皮带夹座（12-19 第 2 轮评审 P0-05 重画）：原来螺钉轴在 Y −52.6，离后伸臂底面只有 0.6，螺钉头、螺母都没有平的座面。
    # 现在：带背贴夹座正面 Z −79.3；带宽上面一条 0.5 高的支点筋；每个带头一块带齿压板（belt_plate），2 × M3×12 在带宽下面
    # Y −64.5，从压板后面（−Z）拧，螺母从夹座底面推进槽里（装好小车以后也能装）。
    p = p.union(box(CLAMP_X, (BELT_Y[1] + 0.4, CLAMP_Y[1]), (BP_FACE_Z, CLAMP_FACE_Z + 0.01)))       # 支点筋
    for xs in BP_SCREWS:
        for x in xs:
            p = p.cut(cyl_z(x, BP_SCREW_Y, CLAMP_Z[0] - 1, CLAMP_Z[1] + 1, M3_CL))
            p = p.cut(box((x - 2.85, x + 2.85), (CLAMP_Y[0] - 1, BP_SCREW_Y + 3.2), (-76.9, -74.3)))  # M3 螺母槽 5.7 × 2.6
    # 拖链连接块（第 3 轮改成可拆）：2 × M3×20 从后伸臂上面（Y −45）穿下去，拧进连接块里的六角螺母
    for x, z in TAB_SCREWS:
        p = p.cut(cyl_y(x, z, ARM_Y[0] - 1, ARM_Y[1] + 1, M3_CL))
    # 后伸臂两个端面：M3 底孔，拧 M3×8 圆头内六角（12-21 起，原 M3×6）当缓冲器的撞击面（钢头，不让缓冲器顶杆直接打在 PETG 上）
    for xf, sg in ((ARM_X[1], +1), (ARM_X[0], -1)):
        p = p.cut(cyl_x(DAMP_Y, DAMP_Z, *sorted((xf + 0.01 * sg, xf - sg * 10.0)), M3_TAP))  # 12-21：深 10（M3×8 + 2 余量；两端孔之间还剩 4 mm）
    # 限位开关支架 2 × 2 × M3 底孔（从下面拧 M3×8，进板 4 mm）
    for sg in (+1, -1):
        for x in sw_root_screws(sg):
            p = p.cut(cyl_y(x, LEAF_ZC, PL_Y[0] - 1, PL_Y[0] + 4.5, M3_TAP))
    # 减重 + 造型：板面两条斜槽
    for x in (-72.0, -18.0):
        p = p.cut(box((x - 3, x + 3), (PL_Y[0] - 1, PL_Y[0] + 2.0), (PL_Z[0] + 3, PL_Z[1] - 3)))
    return p


DRV_X = (210.0, 300.0)
DRV_Z_TOWER = (-110.0, -72.5)
DRV_Z_BOX = (-150.0, -112.0)
DRV_BOX_Y = (TABLE_Y, -50.0)
DRV_EAR_SCREWS = (200.0, 273.0)
DRV_EARS_X = (194.0, 278.0)   # +X 耳外沿离 F 夹垫块（281）3 mm
# 盖柱：−X 靠拖链那一角往 +X 挪到 +14（让开拖链固定槽后面的螺母），其余三角 +5
LID_POSTS = [(DRV_X[0] + 14, DRV_Z_BOX[0] + 5), (DRV_X[0] + 5, DRV_Z_BOX[1] - 5), (DRV_X[1] - 5, DRV_Z_BOX[0] + 5), (DRV_X[1] - 5, DRV_Z_BOX[1] - 5)]


# 12-19（外部评审）：原来电机直接坐在塔顶，4 个 M3 孔里两个落在塔外（Z −70.9，塔只到 −72.5），一个是拧不到的 6 mm 盲孔；
# 塔里带轮腔只有 15 mm 深，42 步进 24 mm 的轴会顶到腔底。改成：
#   ① 可拆电机板（3 mm）：在桌上先用 4 × M3×6 从板下面把电机拧上（板是单独的，四个孔都拧得到），
#      再把“板 + 电机 + 带轮”放到塔顶，用 3 × M3×12 从上面拧进塔（两颗在 +X 侧，一颗在 −X 下角的小耳朵上）。
#   ② 塔顶降到 Y −53（电机面仍在 −50），电机螺钉头的位置留 Ø7 让位坑；腔底降到 −70，正下方 Ø12 通孔让电机轴。
PLATE_T = 3.0
MP_X = (MOTOR_X - 31.0, MOTOR_X + 31.0)
MP_Z = (DRV_Z_TOWER[0], -63.0)
MP_SCREWS = [(MOTOR_X + 27.0, -80.0), (MOTOR_X + 27.0, -93.0), (MOTOR_X - 27.5, -105.5)]


def motor_plate():
    pl = box(MP_X, (MOTOR_FACE_Y - PLATE_T, MOTOR_FACE_Y), MP_Z)
    pl = chamfer_all(pl, 0.6)
    pl = pl.cut(cyl_y(MOTOR_X, PULLEY_Z, MOTOR_FACE_Y - PLATE_T - 1, MOTOR_FACE_Y + 1, 23.0))
    for dx in (-15.5, 15.5):
        for dz in (-15.5, 15.5):
            pl = pl.cut(cyl_y(MOTOR_X + dx, PULLEY_Z + dz, MOTOR_FACE_Y - PLATE_T - 1, MOTOR_FACE_Y + 1, M3_CL))
    for x, z in MP_SCREWS:
        pl = pl.cut(cyl_y(x, z, MOTOR_FACE_Y - PLATE_T - 1, MOTOR_FACE_Y + 1, M3_CL))
    # 板正面（+Z，靠型材那一边）伸出塔外 9.5 mm，悬在型材顶面上方 9 mm
    # 第 4 轮：−X 前角让出 +X 缓冲座第二颗 M5×12 的头和内六角扳手（螺钉在 X 212.5、Z −62）。缺口在电机方块
    # 外角（NEMA17 本身就是倒角），离最近的电机螺钉头还有 0.7 mm，孔壁剩 1.7 mm。
    pl = pl.cut(box((MP_X[0] - 1, MOTOR_X - 18.0), (MOTOR_FACE_Y - PLATE_T - 1, MOTOR_FACE_Y + 1), (-68.5, MP_Z[1] + 1)))
    return pl


def drive_seat():
    top = MOTOR_FACE_Y - PLATE_T
    # 电机塔：桌面到电机板底面，前面贴 2040 后侧面；+X 加宽到 +31 放两颗板螺钉
    tower = box((MOTOR_X - 24, MOTOR_X + 31), (TABLE_Y, top), DRV_Z_TOWER)
    tower = tower.union(box((MOTOR_X - 31, MOTOR_X - 24), (TABLE_Y, top), (DRV_Z_TOWER[0], DRV_Z_TOWER[0] + 6)))  # −X 下角小耳朵
    # 带轮腔：朝 −X 开口，让两条带出去；顶面敞开（电机板就是顶盖），底到 Y −70
    # 腔的 Z 范围 −101…−75.5：两条带在 −80 / −92.7，带轮外缘到约 −95；下沿留 9 mm 实心墙放板螺钉
    tower = tower.cut(box((MOTOR_X - 32, MOTOR_X + 12), (-70.0, top + 1), (-101.0, DRV_Z_TOWER[1] - 3)))
    tower = tower.cut(cyl_y(MOTOR_X, PULLEY_Z, TABLE_Y - 1, -69.0, 12.0))          # 电机轴通孔（轴长 ≤ 32 都不顶）
    for dx in (-15.5, 15.5):                                                         # 电机螺钉头让位坑
        for dz in (-15.5, 15.5):
            tower = tower.cut(cyl_y(MOTOR_X + dx, PULLEY_Z + dz, top - 4.0, top + 1, 7.0))
    for x, z in MP_SCREWS:                                                           # 电机板螺钉：M3 底孔 12 深
        tower = tower.cut(cyl_y(x, z, top - 12.0, top + 1, M3_TAP))
    # 与 2040 后侧面连接：12-19 第 2 轮评审 P0-05：原来法兰先切 M5 孔再和塔合并，孔被塔重新填死（X 216 / 252 处 Z −120…−72.5
    # 全是实心）。现在法兰从塔两边伸出去成两个外露耳座（X 200 / 273），所有实体合并完以后最后再切孔（见函数末尾），
    # 耳座后面（−Z）没有东西挡，M5×12 的头和 4 mm 内六角扳手都能顺着轴线进去。
    flange = box(DRV_EARS_X, (TABLE_Y, BASE_Y[1] - 1), (BASE_Z[0] - M5_UNDER_HEAD, BASE_Z[0]))
    # 电控盒：TMC2209 + 5×20 保险丝座 + DC-099，毛净空 85.2 × 33.2 × 29.6，另扣柱、接头和线束。P8 外置
    bx = box(DRV_X, DRV_BOX_Y, DRV_Z_BOX)
    bx = bx.cut(box((DRV_X[0] + 2.4, DRV_X[1] - 2.4), (TABLE_Y + 2.4, DRV_BOX_Y[1] + 1), (DRV_Z_BOX[0] + 2.4, DRV_Z_BOX[1] - 2.4)))
    # 盒和塔之间的走线孔（电机线、限位线）
    link = box((MOTOR_X - 24, MOTOR_X + 24), (TABLE_Y, TABLE_Y + 22), (DRV_Z_BOX[1] - 1, DRV_Z_TOWER[0] + 1))
    s = tower.union(flange).union(bx).union(link)
    s = s.cut(box((MOTOR_X - 14, MOTOR_X + 14), (TABLE_Y + 3, TABLE_Y + 14), (DRV_Z_BOX[1] - 3, DRV_Z_TOWER[0] + 4)))
    # 后面（朝人）：DC-099 Ø8.1，旁边刻 24V
    s = s.cut(cyl_z(DRV_X[1] - 18, -66.0, DRV_Z_BOX[0] - 1, DRV_Z_BOX[0] + 3, 8.1))
    # −X 面：拖链固定端（2 × M3）+ 拖链线进线口
    # 拖链定端：2 条 M3 长槽（沿 Y ±4），孔距 2–18 都能装。12-19：槽心改到 Y −76 / −66（原来 −79.5 的槽切出了底面），
    # 并把这一角的盖柱往 +X 挪（原来盖柱正好挡住槽后面放螺母的位置）
    # 第 4 轮收口：R38 拖链定端在 Z −184，盒子只到 −150 → −X 面加一片 5 mm 拖链耳（Y 桌面…+20，Z 到定端外 8），
    # 两条 M3 长槽在耳上，螺母在耳的 +X 面（耳后面空着，手指和扳手都进得去）
    ear = box((DRV_X[0], DRV_X[0] + 5.0), (TABLE_Y, TABLE_Y + CHAIN_W), (CHAIN_Z_FIX - 8.0, DRV_Z_BOX[0] + 2.4))
    s = s.union(ear)
    for yc in (TABLE_Y + 6.0, TABLE_Y + 14.0):
        s = s.cut(cq.Workplane("YZ", origin=(DRV_X[0] - 1, 0, 0)).center(yc, CHAIN_Z_FIX)
                  .slot2D(3.4 + 8.0, 3.4, 0).extrude(7))
    s = s.cut(box((DRV_X[0] - 1, DRV_X[0] + 3), (TABLE_Y + 3, TABLE_Y + 15), CHAIN_ENTRY_Z))
    # +X 面：限位线 / 备用孔 Ø6
    s = s.cut(cyl_x(-70.0, -131.0, DRV_X[1] - 3, DRV_X[1] + 1, 6.0))
    # 盖子的 4 × M3 底孔
    for x, z in LID_POSTS:
        s = s.union(box((x - 3.5, x + 3.5), (TABLE_Y, DRV_BOX_Y[1]), (z - 3.5, z + 3.5)))
        s = s.cut(cyl_y(x, z, DRV_BOX_Y[1] - 10, DRV_BOX_Y[1] + 1, M3_TAP))
    # 最后切法兰耳座的 M5 孔 + 扳手通道（螺钉头 Ø9.5、后面 40 mm 内不许有实体）
    for x in DRV_EAR_SCREWS:
        s = s.cut(cyl_z(x, REAR_SLOT_Y, BASE_Z[0] - M5_UNDER_HEAD - 1, BASE_Z[0] + 1, M5_CL))
        s = s.cut(cyl_z(x, REAR_SLOT_Y, BASE_Z[0] - M5_UNDER_HEAD - 40, BASE_Z[0] - M5_UNDER_HEAD, M5_HEAD + 1.0))
    return s


def drive_seat_tool_paths():
    """驱动座两颗 M5 的螺钉头 + 扳手通道（查干涉用，不许碰任何实体）。"""
    out = None
    for x in DRV_EAR_SCREWS:
        c = cyl_z(x, REAR_SLOT_Y, BASE_Z[0] - M5_UNDER_HEAD - 40, BASE_Z[0] - M5_UNDER_HEAD - 0.05, M5_HEAD)
        out = c if out is None else out.union(c)
    return out


# 第 3 轮评审 P0-05：急停不能只在跟车走的电子舱上。固定急停 = 22 mm 红色蘑菇头（施耐德 XB2-BS542 自带 1 NC + 加装 1 只 ZB2-BE102，同为 XB2/ZB2 系列），
# 装在驱动座盖上的打印塔里（固定在导轨端，操作者一伸手就到）。第 4 轮收口（S2，Codex 按施耐德尺寸图核算：面板后 42.5 + 第二层触点 24 ≈ 66.5 mm）：塔内腔 X 40 × Z 34、深 80（顶板以下），留 13 mm 余量，顶板 3 mm 开 Ø22.4 孔，
# 带 3.2 防转缺口；塔底整个敞开（盖子在塔下开 40 × 34 方口），从下面装触点、走线。蘑菇头 Ø40 在塔顶上面。
ESTOP_X, ESTOP_Z = 260.0, -131.0
ESTOP_WALL_X, ESTOP_WALL_Z = 2.4, 2.0
ESTOP_TOWER = ((ESTOP_X - 20.0 - ESTOP_WALL_X, ESTOP_X + 20.0 + ESTOP_WALL_X), (ESTOP_Z - 17.0 - ESTOP_WALL_Z, ESTOP_Z + 17.0 + ESTOP_WALL_Z))
ESTOP_TOP_Y = DRV_BOX_Y[1] + 3.0 + 83.0   # 顶板 3 + 内腔 80


def estop_head():
    """外购件包络：蘑菇头 Ø40 × 33（含旋转复位行程），塔顶以上。"""
    return cq.Workplane("XZ").circle(20.0).extrude(-33.0).translate((ESTOP_X, ESTOP_TOP_Y, ESTOP_Z))


def drive_lid():
    lid = box(DRV_X, (DRV_BOX_Y[1], DRV_BOX_Y[1] + 3.0), DRV_Z_BOX)
    lid = chamfer_all(lid, 1.2)
    y0 = DRV_BOX_Y[1] + 3.0 - 0.01
    tw = box(ESTOP_TOWER[0], (y0, ESTOP_TOP_Y), ESTOP_TOWER[1])
    tw = tw.cut(box((ESTOP_TOWER[0][0] + ESTOP_WALL_X, ESTOP_TOWER[0][1] - ESTOP_WALL_X), (y0 - 1, ESTOP_TOP_Y - 3.0),
                    (ESTOP_TOWER[1][0] + ESTOP_WALL_Z, ESTOP_TOWER[1][1] - ESTOP_WALL_Z)))
    tw = chamfer_all(tw, 0.8)
    tw = tw.cut(cyl_y(ESTOP_X, ESTOP_Z, ESTOP_TOP_Y - 4, ESTOP_TOP_Y + 1, 22.4))
    tw = tw.cut(box((ESTOP_X - 1.6, ESTOP_X + 1.6), (ESTOP_TOP_Y - 4, ESTOP_TOP_Y + 1), (ESTOP_Z + 10.5, ESTOP_Z + 12.5)))
    lid = lid.union(tw)
    # 塔底整个敞开（= 内腔截面）：盖子拿下来倒过来，就能把固定座 + 两层触点从下面推上去卡在头上、拧固定座螺丝，线也从这里进电控盒
    lid = lid.cut(box((ESTOP_TOWER[0][0] + ESTOP_WALL_X, ESTOP_TOWER[0][1] - ESTOP_WALL_X), (DRV_BOX_Y[1] - 1, DRV_BOX_Y[1] + 4),
                      (ESTOP_TOWER[1][0] + ESTOP_WALL_Z, ESTOP_TOWER[1][1] - ESTOP_WALL_Z)))
    for x, z in LID_POSTS:
        lid = lid.cut(cyl_y(x, z, DRV_BOX_Y[1] - 1, DRV_BOX_Y[1] + 4, M3_CL))
    # 散热槽 7 条（TMC2209 上方）
    for i in range(7):
        x = DRV_X[0] + 22 + i * 7
        lid = lid.cut(box((x, x + 3), (DRV_BOX_Y[1] - 1, DRV_BOX_Y[1] + 4), (DRV_Z_BOX[0] + 10, DRV_Z_BOX[1] - 10)))
    return lid


IDL_X = (-340.0, -300.0)


def idler_seat():
    # 叉形：上下两层夹住光面惰轮，M5 竖轴
    # 12-19（外部评审）：上叉原来只有 Y −51…−50 的 1 mm，M5 沉头又切穿了它，螺钉头没地方压。顶面提到 Y −44（上叉 7 mm），
    # 沉头只留 2 mm 深。M5×35（从 −46 到 −81）+ 下面 M5 防松螺母；惰轮上下各垫 M5 平垫把它垫到带的高度。
    # 12-19 第 2 轮：叉口 = 两只 F625ZZ（宽 10）+ 上下两只打印隔套（各 2.0，只压内圈）+ 0.2 间隙 = 14.2。
    # 螺母槽改成六角（防转），槽顶在 Y −75：M5×35 从 −46 到 −81，尼龙防松螺母（厚 5）在 −80…−75，螺钉穿出 1 mm，尼龙圈吃满。
    gap = (IDLER_Y[0] - 2.0 - 0.1, IDLER_Y[1] + 2.0 + 0.1)
    body = box(IDL_X, (TABLE_Y, -44.0), (-110.0, BASE_Z[0]))
    body = body.cut(box((IDL_X[0] - 1, IDL_X[1] + 1), gap, (-104.0, BASE_Z[0] - 4)))
    body = body.cut(cyl_y(IDLER_X, IDLER_Z, TABLE_Y - 1, -43.0, M5_CL))
    body = body.cut(cyl_y(IDLER_X, IDLER_Z, -46.0, -43.0, M5_HEAD))       # 上面沉头 2 mm
    nut = cq.Workplane("XZ").polygon(6, 8.1 / 0.866).extrude(-(-75.0 - (TABLE_Y - 1))).translate((IDLER_X, TABLE_Y - 1, IDLER_Z))
    body = body.cut(nut)
    # 法兰：贴 2040 后侧面，2 个 M5 长槽孔（±5 mm 张紧），头下 6.6 → M5×12
    fl = box((IDL_X[0] - 12, IDL_X[1] + 12), (TABLE_Y, BASE_Y[1] - 1), (BASE_Z[0] - M5_UNDER_HEAD, BASE_Z[0]))
    for x in (IDL_X[0] - 6, IDL_X[1] + 6):
        slot = (cq.Workplane("XY").slot2D(10 + M5_CL, M5_CL).extrude(M5_UNDER_HEAD + 2)
                .translate((x, REAR_SLOT_Y, BASE_Z[0] - M5_UNDER_HEAD - 1)))
        fl = fl.cut(slot)
    return chamfer_all(body.union(fl), 0.6)


def idler_spacer():
    """惰轮隔套（打印 ×2）：Ø5.4 / Ø7.0 × 2.0，只压 F625ZZ 内圈（内圈外径约 7.5，不碰防尘盖）。"""
    return cq.Workplane("XZ").circle(3.5).circle(2.7).extrude(-2.0)


def belt_plate():
    """皮带压板（打印 ×1，平放打印齿朝上）。在 X 范围 0…24 画，装配时平移到 BP_PLATES。两个带头在 X −18 对接。
    GT2 齿槽：节距 2、槽宽 1.1、深 0.8，槽沿 Y（和带齿平行）。"""
    w = BP_PLATES[0][1] - BP_PLATES[0][0]
    p = box((0, w), (CLAMP_Y[0] + 0.5, ARM_Y[0] - 0.4), (BP_FACE_Z - BP_T, BP_FACE_Z))
    p = chamfer_all(p, 0.4)
    for i in range(int(w / 2.0)):
        x = 1.0 + i * 2.0
        p = p.cut(box((x - 0.55, x + 0.55), (BELT_Y[0] - 0.5, BELT_Y[1] + 0.3), (BP_FACE_Z - 0.8, BP_FACE_Z + 0.1)))
    for x in BP_SCREWS[0]:
        p = p.cut(cyl_z(x - BP_PLATES[0][0], BP_SCREW_Y, BP_FACE_Z - BP_T - 1, BP_FACE_Z + 1, M3_CL))
    return p


def belt_plates_placed():
    return [belt_plate().translate((xr[0], 0, 0)) for xr in BP_PLATES]


def chain_tab():
    """拖链连接块（打印 ×1，第 3 轮评审 P0-04 从转接板上拆出来）。挂在后伸臂下面（Y −66.5…−52），拖链移动端头压在它下面：
    2 条沿 X 的 M3 长槽（端头孔距 6–18 都能装），M3×14 + 平垫 + 螺母。连接块本身用 2 × M3×20 从后伸臂上面拧进来，
    螺母从连接块底面推进六角槽（Y −66.5…−62.4），螺钉末端 Y −65 和螺母底面齐平。
    装配：先夹皮带（压板后面到 Z −121 整片空着，内六角扳手直着进），再装连接块和拖链。"""
    t = box(TAB_X, TAB_Y, TAB_Z)
    xm = (TAB_X[0] + TAB_X[1]) / 2
    for x in (xm - 6.0, xm + 6.0):
        t = t.cut(cq.Workplane("XZ", origin=(0, TAB_Y[1] + 1, 0)).center(x, CHAIN_Z_MOVE).slot2D(3.4 + 6.0, 3.4)
                  .extrude(TAB_Y[1] + 1 - (TAB_Y[0] - 1)))
        t = t.cut(cq.Workplane("XZ", origin=(0, TAB_Y[1] + 1, 0)).center(x, CHAIN_Z_MOVE).slot2D(6.6 + 6.0, 6.6)
                  .extrude(TAB_Y[1] + 1 - (TAB_Y[0] + TAB_CLAMP_T)))
    for x, z in TAB_SCREWS:
        t = t.cut(cyl_y(x, z, TAB_Y[0] - 1, TAB_Y[1] + 1, M3_CL))
        t = t.cut(cq.Workplane("XZ").polygon(6, 5.7 / 0.866).extrude(-4.1).translate((x, TAB_Y[0] - 0.01, z)))
    return chamfer_all(t, 0.5)


def _rng(a, b):
    return (min(a, b), max(a, b))


DS_WALL = 20.0          # 缓冲座墙厚（X）
DS_NUT_AT = (12.5, 16.7)  # 墙里的六角螺母槽（离墙面的深度），RB0806 自带 M8×1 螺母：对边 12、厚 4
# 12-19 第 3 轮评审 P0-04：原来两颗 M5 在离墙 30 / 38，间距 8 < 头径 8.5，而且就在缓冲器本体正下方（头顶 Y −50.4 碰 M8 本体）。
# 缓冲器本体 + 顶杆从墙面往外伸到 42.65；螺钉挪到它外面 48 / 58.5（间距 10.5：头 Ø8.5 之间留 2，两只 T 型螺母各 ≤ 10 长也放得下），
# 螺钉正上方没有任何东西，扳手竖直进。
DS_BASE = 66.0
DS_SCREWS = (48.0, 58.5)   # 第 4 轮：+X 端第二颗原在 60（头 Ø8.5 伸进电机板悬出部分），现 58.5 + 电机板缺口


def damper_seat(sign: int):
    """缓冲座（硬止挡 + 油压缓冲器座）。sign = +1 在 +X 端，−1 在 −X 端。
    12-19 第 2 轮评审：原来的 Ø10×8 橡胶柱没有吸能 / 反力数据。换 SMC RB0806（M8×1，行程 6，最大吸能 2.94 J，最大推力 245 N，
    碰撞速度 0.05–5 m/s，厂家说明可不加外部止挡）。最坏回灌：0.73 kg 以 0.8 m/s（固件速度上限）+ 步进转子 ≈ 0.27 J，余量 10 倍。
    墙面 = 硬止挡（后伸臂端面在 x = ±160 顶到墙）；缓冲器从墙里穿过，墙里一个六角螺母槽（螺母从上面放进去，防转），
    墙外面再拧第二只螺母锁紧。顶杆伸出墙面 DAMP_PROUD = 4.15（用打印的定位规 damper_gauge 对），后伸臂端面上的 M3 圆头撞上去。
    2 × M5×12 拧进 2040 顶面 Z −62 槽：先装座，再装缓冲器（缓冲器在螺钉正上方）。"""
    x_face = (ARM_X[1] if sign > 0 else ARM_X[0]) + sign * STOP_X
    X = lambda d0, d1: _rng(x_face + sign * d0, x_face + sign * d1)
    top = -42.0
    s = box(X(0, DS_BASE), (BASE_Y[1], BASE_Y[1] + 3.0), (SLOT_ACC_Z - 10, -57.0))
    s = s.union(box(X(DS_SCREWS[0] - 7.0, DS_BASE), (BASE_Y[1], BASE_Y[1] + M5_UNDER_HEAD), (SLOT_ACC_Z - 7, SLOT_ACC_Z + 5.0)))
    s = s.union(box(X(DS_WALL - 0.01, DS_SCREWS[0] - 6.99), (BASE_Y[1], BASE_Y[1] + 3.0), (SLOT_ACC_Z - 7, SLOT_ACC_Z + 5.0)))
    s = s.union(box(X(0, DS_WALL), (BASE_Y[1], top), (-76.0, -60.0)))   # 墙往后探出型材 4 mm，前沿 Z −60 让开轴承座
    s = chamfer_all(s, 0.6)
    s = s.cut(cyl_x(DAMP_Y, DAMP_Z, *X(-1, DS_WALL + 1), 8.4))                                       # M8 过孔
    s = s.cut(box(X(DS_NUT_AT[0], DS_NUT_AT[1]), (DAMP_Y - 6.15, top + 1), (DAMP_Z - 7.2, DAMP_Z + 7.2)))  # 螺母槽（对边 12 竖着放）
    s = s.cut(cyl_x(DAMP_Y, DAMP_Z, *X(-0.01, 2.0), 7.0))                                             # 墙面小沉孔：M3 头进得去
    for dx in DS_SCREWS:
        x = x_face + sign * dx
        s = s.cut(cyl_y(x, SLOT_ACC_Z, BASE_Y[1] - 1, BASE_Y[1] + 10, M5_CL))
        s = s.cut(cyl_y(x, SLOT_ACC_Z, BASE_Y[1] + M5_UNDER_HEAD, BASE_Y[1] + 12, M5_HEAD))
    return s


def damper(sign: int, stroke: float = 0.0):
    """外购件包络：RB0806（顶杆按伸出画；stroke = 被压进去多少）。本体 M8 × 33.4、顶杆 Ø3 × 13.4、两只 M8 螺母。"""
    x_face = (ARM_X[1] if sign > 0 else ARM_X[0]) + sign * STOP_X
    # 第 3 轮评审 P1-08：压缩时只有顶杆缩进本体，本体和螺母不动（原来整个本体跟着顶杆后退）。
    tip = x_face - sign * (DAMP_PROUD - stroke)
    body0 = x_face - sign * DAMP_PROUD + sign * DAMP_ROD_EXT
    body1 = body0 + sign * DAMP_BODY_L
    d = cyl_x(DAMP_Y, DAMP_Z, *_rng(tip, body0), 3.0).union(cyl_x(DAMP_Y, DAMP_Z, *_rng(body0, body1), 8.0))
    nut_out = x_face + sign * DS_WALL
    nut = cq.Workplane("YZ").polygon(6, 13.9).extrude(4.0).translate((min(nut_out, nut_out + sign * 4.0), DAMP_Y, DAMP_Z))
    return d.union(nut)


def strike_screw(sign: int):
    """外购件包络：后伸臂端面上的 M3×8 圆头（ISO 7380：Ø5.7 × 1.65），随小车走。"""
    xf = ARM_X[1] if sign > 0 else ARM_X[0]
    return cyl_x(DAMP_Y, DAMP_Z, *_rng(xf, xf + sign * STRIKE_H), 5.7)


GAUGE_PARTS = {  # 第 3 轮评审 P0-03：凸轮和缓冲座在长槽里能沿 X 滑，靠定位尺从 2040 端面定位（对位，不是测量）
    "定位尺_凸轮_+X": (+1, "cam"), "定位尺_凸轮_-X": (-1, "cam"),
    "定位尺_缓冲座_+X": (+1, "seat"), "定位尺_缓冲座_-X": (-1, "seat"),
}


def part_outer_x(sign: int, kind: str) -> float:
    if kind == "cam":
        return SW_ROLLER_X[sign] + sign * (CAM_FLAT_END + 14.0)
    return (ARM_X[1] if sign > 0 else ARM_X[0]) + sign * (STOP_X + DS_BASE)


def locating_gauge(sign: int, kind: str):
    """定位尺（打印 ×4）：一根 8 × 4 的条，一头有 3 mm 的钩子扣住 2040 端面，另一头顶住凸轮 / 缓冲座外端。
    装法：零件的 M5 先拧到半紧，定位尺钩住端面、平贴型材面（凸轮用前面、缓冲座用顶面），把零件推到顶住尺子，拧紧，拿走尺子。
    凸轮、缓冲座装好以后再装 F 夹垫块和刻度条（它们会占这段型材面）。"""
    end = BASE_X[1] if sign > 0 else BASE_X[0]
    x0 = part_outer_x(sign, kind)
    bar = box(_rng(x0, end), (0, 4), (0, 8))
    lip = box(_rng(end, end + sign * 3.0), (0, 4), (-10.0, 8))
    g = bar.union(lip)
    return g


def damper_gauge():
    """缓冲器定位规（打印 ×1）：U 形片，厚 DAMP_PROUD = 4.15。贴着墙面卡在顶杆上，拧缓冲器直到顶杆端面和定位规外面齐平，
    再拧紧墙外的螺母。这是对位，不是测量：不需要任何量具，也不会因为到货件不同而要换零件。"""
    g = box((0, DAMP_PROUD), (-10, 10), (-8, 8))
    g = g.cut(box((-1, DAMP_PROUD + 1), (-1.8, 11), (-1.8, 1.8)))
    return g


# ---------------------------------------------------------------- 小车上的限位开关（12-19，第 2 轮评审重画）
# 欧姆龙 SS-01GL2（金合金触点，微电流用；SS-5GL2 是银触点，最小负载 5 V 160 mA，我们的回路只有几毫安，所以换掉）。
# 外形和 SS-5GL2 一样：本体 19.8 × 6.4 × 10.2，2 × Ø2.35 孔距 9.5；从安装孔中心线（竖向）量：FP ≤ 19.3、OP 14.5 ± 0.8、
# OT ≥ 1.2、OF ≤ 0.49 N。第 2 轮评审指出：横向 14.5 是从“内侧孔”量到动作时滚轮中心，所以滚轮中心离两孔中点 9.75（原来写成 5）；
# 本体基面到孔中心是 2.5，最大外形到按钮那边按 7.7 算（包络两头都取大的：上 2.9、下 7.7）。
# 只靠刚性尺寸压滚轮做不到“一定动作又一定不压到底”（要 ≤ 13.7 才一定动作，要 ≥ 14.1 才一定不到底），
# 所以开关装在 PETG 弹片上，弹片吃掉多出来的行程。12-19 第 2 轮：弹片加长、变软（k ≈ 0.9 N/mm），
# 开关到底以后的力最多 ≈ 1.6 N（原来 ≈ 4 N）；弹片尖上方 2.2 mm 是转接板底面，作限挠挡（弹片最大应变 0.9 %）。
SW_L, SW_T, SW_H = 19.8, 6.4, 10.2
SW_UP, SW_DOWN = 2.9, 7.7        # 孔中心到本体上沿 / 到按钮那边（取大值做包络）
SW_FP_MAX, SW_OP, SW_OP_TOL = 19.3, 14.5, 0.8
SW_ROLL_R = 2.4
SW_ROLL_DX = 9.75                # 滚轮中心离两孔中点（往外，摆杆铰在里端）
SW_Z = (-27.5, -21.1)            # 本体在 2040 前面以外（刻度尺前沿 Z −30）
SW_YH = -57.0                    # 安装孔中心高度
LEAF_K = 0.9                     # N/mm，弹片
SW_OF = 0.49
# 第 3 轮评审 P0-03：12.9 + 0.3 + 0.49/0.9 = 13.744 > OP 下限 13.7，最坏组合不保证动作。改 12.5：
#   一定动作：12.5 + 0.3（打印/装配）+ 0.544（OF 最大时弹片让）= 13.344 ≤ 13.7，余 0.356。
#   最早的开关（OP 15.3、OT 只保证 1.2 → 到底位置 ≥ 14.1）：平台最深 12.2，弹片要让 ≤ 1.9 < 限挠 2.2（几何上一定让得开），
#   开关到底时受的力 ≤ 弹片在限挠处的力 0.9 × 2.2 = 1.98 N（欧姆龙没给到底力的上限，这一端是按力有界论证，不是按行程）。
CAM_PRESS = 12.5
CAM_TOP = SW_YH - CAM_PRESS      # −69.9
CAM_SLOPE = 0.57735              # tan 30°
CAM_Y0 = TABLE_Y + 1.0           # 斜面起点高度（滚轮自由时最低 −76.3，斜面从更低的地方起）
SW_BODY_X = {+1: (5.0, 5.0 + SW_L), -1: (-91.0 - SW_L, -91.0)}
SW_ROLLER_X = {k: (v[0] + v[1]) / 2 + k * SW_ROLL_DX for k, v in SW_BODY_X.items()}   # +24.65 / −110.65
LEAF_T = 1.6
LEAF_Y = (-51.6 - LEAF_T, -51.6)  # 上面离转接板底面 2.6
LEAF_Z = (-33.5, -27.5)           # 弹片宽 6
LEAF_ZC = (LEAF_Z[0] + LEAF_Z[1]) / 2
LEAF_STOP = 2.2                   # 弹片尖上面的小凸台到转接板底面
WALL_Y = (-60.0, -54.0)
WALL_Z = (-34.5, -27.5)           # 7 mm 厚：2 × M2×12 内六角 + M2 平垫（穿开关 6.4，自攻进墙 Ø1.6 底孔 5.6；12-21 统一螺丝，原 M2.3 自攻）
ROOT_IN, ROOT_OUT = 22.0, 8.0     # 根部座子：开关里端往里 8…22 mm


def sw_root_screws(sign: int):
    xi = SW_BODY_X[sign][0] if sign > 0 else SW_BODY_X[sign][1]
    return (xi - sign * 12.0, xi - sign * 18.0)


def _trip_offset():
    """滚轮刚好动作时，滚轮中心在平台起点以里多少（X）。"""
    m = CAM_SLOPE
    lift = SW_OF / LEAF_K                              # 动作力让弹片往上让
    y_bottom = SW_YH + lift - SW_OP                    # 动作时滚轮下沿
    y_line = y_bottom - SW_ROLL_R * ((1 + m * m) ** 0.5 - 1)
    return (y_line - CAM_TOP) / m * -1.0               # 平台起点以里的距离（正数）


CAM_FLAT = SW_NOM + _trip_offset()                     # 小车到这里滚轮中心到平台起点（≈ 152.6）
CAM_FLAT_END = STOP_X + SW_ROLL_R + 3.0                # 平台一直到硬止挡 + 滚轮半径 + 3 mm 余量，外面才是安装耳


def trip_window():
    """动作位置范围（OP ± 0.8、打印 ± 0.3），给文档用。"""
    m = CAM_SLOPE
    d = (SW_OP_TOL + 0.3) / m
    return SW_NOM - d, SW_NOM + d


def switch_bracket(sign: int):
    """开关支架（打印件，侧放打印：弹片在层平面里弯）。2 × M3×8 从下面拧进转接板底面；开关用 2 × M2×12 内六角 + M2 平垫
    （12-21 统一螺丝：欧姆龙推荐 M2.3，这里用和飞轮同一包的 M2）穿过开关 Ø2.35 孔拧进墙上的 Ø1.6 底孔（PETG 自攻），每边间隙约 0.17 mm，对 150 ± 3 的动作位置可忽略。"""
    xb = SW_BODY_X[sign]
    xi, xo = (xb[0], xb[1]) if sign > 0 else (xb[1], xb[0])        # 里端、外端
    root = box(_rng(xi - sign * ROOT_IN, xi - sign * ROOT_OUT), (LEAF_Y[0], PL_Y[0]), (LEAF_Z[0] - 2.0, LEAF_Z[1]))
    leaf = box(_rng(xi - sign * (ROOT_OUT + 0.5), xo), LEAF_Y, LEAF_Z)
    tip = box(_rng(xo - sign * 4.0, xo), (WALL_Y[1] - 0.01, LEAF_Y[0] + 0.01), LEAF_Z)
    stop = box(_rng(xo - sign * 4.0, xo), (LEAF_Y[1] - 0.01, PL_Y[0] - LEAF_STOP), LEAF_Z)          # 限挠凸台
    wall = box(_rng(xi, xo), WALL_Y, WALL_Z)
    b = root.union(leaf).union(tip).union(stop).union(wall)
    # 根部圆角（弹片上表面和根部座子的内角，2 mm 三角筋）：弯曲应力最大在这里
    xr = xi - sign * ROOT_OUT
    fil = (cq.Workplane("XY").polyline([(xr, LEAF_Y[1] - 0.01), (xr + sign * 2.0, LEAF_Y[1] - 0.01), (xr, LEAF_Y[1] + 2.0)]).close()
           .extrude(LEAF_Z[1] - LEAF_Z[0]).translate((0, 0, LEAF_Z[0])))
    b = b.union(fil)
    xc = (xb[0] + xb[1]) / 2
    for dx in (-4.75, 4.75):
        b = b.cut(cyl_z(xc + dx, SW_YH, WALL_Z[0] - 1, WALL_Z[1] + 1, 1.6))
    for x in sw_root_screws(sign):
        b = b.cut(cyl_y(x, LEAF_ZC, LEAF_Y[0] - 1, PL_Y[0] + 1, M3_CL))
        b = b.cut(cyl_y(x, LEAF_ZC, LEAF_Y[0] - 1, LEAF_Y[0] + 0.01, M3_HEAD))
    return b


def switch_body(sign: int):
    """外购件包络：开关本体（上 2.9 / 下 7.7，两头都按大的取）。"""
    xb = SW_BODY_X[sign]
    return box(xb, (SW_YH - SW_DOWN, SW_YH + SW_UP), SW_Z)


def switch_roller(sign: int, press: float = SW_FP_MAX):
    """外购件包络：滚轮 + 摆杆（按滚轮下沿离孔中心 press 画；摆杆近似成从本体里端到滚轮的一条 2 mm 宽带）。"""
    xr = SW_ROLLER_X[sign]
    zc = (SW_Z[0] + SW_Z[1]) / 2
    yc = SW_YH - press + SW_ROLL_R
    roll = cq.Workplane("XY").circle(SW_ROLL_R).extrude(2.6).translate((xr, yc, zc - 1.3))
    xi = SW_BODY_X[sign][0] if sign > 0 else SW_BODY_X[sign][1]
    lever = box(_rng(xi, xr), (min(yc, SW_YH - SW_DOWN), SW_YH - SW_DOWN + 0.01), (zc - 2.0, zc + 2.0))
    return roll.union(lever)


def switch_roller_free(sign: int):
    return switch_roller(sign, SW_FP_MAX)


def cam_profile_y(sign: int, X: float):
    """凸轮上表面高度（固定坐标 X），给扫掠检查用。"""
    xr = SW_ROLLER_X[sign]
    xf = xr + sign * CAM_FLAT
    d = sign * (X - xf)
    if d >= 0:
        return CAM_TOP if sign * (X - (xr + sign * CAM_FLAT_END)) <= 0 else -66.0
    return max(CAM_Y0, CAM_TOP + d * CAM_SLOPE)


def limit_cam(sign: int):
    """限位凸轮（固定，2040 前面两端）。键插进前面槽（Y −72），1 × M5×12（头下 6.6）拧进 T 型螺母。
    斜面是真 30°（高 11.1、长 19.2，第 2 轮评审指出原来按高 10 算长度、实际 32.4°）。平台一直到硬止挡 + 滚轮半径 + 3 mm，
    安装耳在那外面（原来耳朵伸进滚轮扫掠区）。"""
    xr = SW_ROLLER_X[sign]
    x_flat = xr + sign * CAM_FLAT
    x_ramp = x_flat - sign * (CAM_TOP - CAM_Y0) / CAM_SLOPE
    x_end = xr + sign * CAM_FLAT_END
    x_ear = x_end + sign * 14.0
    y0 = CAM_Y0
    pts = [(x_ramp, y0), (x_flat, CAM_TOP), (x_end, CAM_TOP), (x_end, -66.0), (x_ear, -66.0), (x_ear, y0)]
    z0, z1 = BASE_Z[1], BASE_Z[1] + 12.5
    c = cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)
    c = c.union(box(_rng(x_flat - sign * 6, x_ear - sign * 2), (REAR_SLOT_Y - 2.9, REAR_SLOT_Y + 2.9), (z0 - 2.0, z0 + 0.01)))
    xs = (x_end + x_ear) / 2
    c = c.cut(cyl_z(xs, REAR_SLOT_Y, z0 - 3, z1 + 1, M5_CL))
    c = c.cut(cyl_z(xs, REAR_SLOT_Y, z0 + M5_UNDER_HEAD, z1 + 1, M5_HEAD))
    return c


def lock_block():
    """模式 A 用：U 形叉卡住后伸臂（x = 0），2 × M5×12 拧在 Z −62 槽。12-19 第 2 轮：原来螺钉要穿 21 mm 实心，
    现在叉脚加宽，沉孔到头下 6.6。"""
    g = 0.2
    s = box((ARM_X[0] - 14, ARM_X[1] + 14), (BASE_Y[1], ARM_Y[1] + 4), (SLOT_ACC_Z - 6, SLOT_ACC_Z + 6))
    s = s.cut(box((ARM_X[0] - g, ARM_X[1] + g), (ARM_Y[0] - g, ARM_Y[1] + 5), (SLOT_ACC_Z - 7, SLOT_ACC_Z + 7)))
    s = chamfer_all(s, 0.5)
    for x in (ARM_X[0] - 7, ARM_X[1] + 7):
        s = s.cut(cyl_y(x, SLOT_ACC_Z, BASE_Y[1] - 1, ARM_Y[1] + 5, M5_CL))
        s = s.cut(cyl_y(x, SLOT_ACC_Z, BASE_Y[1] + M5_UNDER_HEAD, ARM_Y[1] + 5, M5_HEAD))
    # 第 3 轮评审 P0-04：后伸臂两端的 M3 撞击钉头（Ø5.7 × 1.65）伸进叉脚 1.45：两边各开 Ø6.6 × 2.2 的让位坑，
    # 叉口仍按后伸臂端面 ±0.2 定位小车。
    for xf, sg in ((ARM_X[1], +1), (ARM_X[0], -1)):
        s = s.cut(cyl_x(DAMP_Y, DAMP_Z, *_rng(xf, xf + sg * (STRIKE_H + 0.55)), 6.6))
    return s


# ---------------------------------------------------------------- 外购件 / 包络（只用来查干涉和出图）
def env_static():
    parts = {
        "2040": box(BASE_X, BASE_Y, BASE_Z),
        "MGN12导轨": box(RAIL_X, (BASE_Y[1], BASE_Y[1] + RAIL_H), (-42 - RAIL_W / 2, -42 + RAIL_W / 2)),
        "42步进": box((MOTOR_X - 21, MOTOR_X + 21), (MOTOR_FACE_Y, MOTOR_FACE_Y + 40), (PULLEY_Z - 21, PULLEY_Z + 21)),
        "带轮": cyl_y(MOTOR_X, PULLEY_Z, BELT_Y[0] - 1.5, MOTOR_FACE_Y - 2, 16.0),
        "电机轴": cyl_y(MOTOR_X, PULLEY_Z, MOTOR_FACE_Y - 24.0, MOTOR_FACE_Y, 5.0),
        "惰轮": cyl_y(IDLER_X, IDLER_Z, IDLER_Y[0], IDLER_Y[1], 18.0),
        "G字夹+X": box((285 - 12, 285 + 12), (BASE_Y[1], BASE_Y[1] + 12), (-81.0, -26.0)),
        "G字夹-X": box((-375 - 12, -375 + 12), (BASE_Y[1], BASE_Y[1] + 12), (-81.0, -26.0)),
        "拖链固定段": box((DRV_X[0] - 230, DRV_X[0] - 0.2), (TABLE_Y, TABLE_Y + CHAIN_W), (CHAIN_Z_FIX - CHAIN_H / 2, CHAIN_Z_FIX + CHAIN_H / 2)),
    }
    return parts


def env_moving(x):
    """随小车平移 x 的东西。"""
    def t(s):
        return s.translate((x, 0, 0))
    parts = {
        "MGN12H": t(box((CAR_X0 - CAR_L / 2, CAR_X0 + CAR_L / 2), (BASE_Y[1] + 3, CAR_TOP), (-42 - CAR_W / 2, -42 + CAR_W / 2))),
        "2020小车段": t(box(PAY_X, PAY_Y, PAY_Z)),
        # 小车段上的零件的包络：电子舱、轴承座（按 PR 2 / PR 3 给的范围）
        "电子舱包络": t(box((-109.4, -34.6), (-41.0, 20.0), (-102.4, -27.0))),  # 实际电子舱 X ≥ −109.4（build_full 用真实模型）
        "轴承座包络": t(box((-26.0, 26.0), (-43.0, 12.0), (-60.0, -3.0))),
    }
    parts.update(chain_moving(x))
    return parts


def chain_moving(x):
    """拖链动段 + 回环包络（回环以小车一半的速度走）。动端在连接块（X −18 + x），两条直段都朝 −X 伸向回环。
    a + πR + b = L，a = 定端 − 回环，b = 动端 − 回环 → 回环 X = (定端 + 动端 + πR − L) / 2。"""
    xm = TAB_X[0] + x
    xl = (DRV_X[0] + xm + math.pi * CHAIN_R - CHAIN_L) / 2
    y = (TABLE_Y, TABLE_Y + CHAIN_W)
    zo, zi = CHAIN_R + CHAIN_H / 2, CHAIN_R - CHAIN_H / 2
    zc = (CHAIN_Z_MOVE + CHAIN_Z_FIX) / 2
    ring = cq.Workplane("XZ", origin=(0, y[1], 0)).center(xl, zc).circle(zo).circle(zi).extrude(CHAIN_W)
    ring = ring.cut(box((xl, xl + zo + 1), (y[0] - 1, y[1] + 1), (zc - zo - 1, zc + zo + 1)))   # 只留 −X 半圈
    out = {"拖链回环": ring}
    if xm - xl > 0.5:
        out["拖链动段"] = box((xl, xm), y, (CHAIN_Z_MOVE - CHAIN_H / 2, CHAIN_Z_MOVE + CHAIN_H / 2))
    if DRV_X[0] - 230 - xl > 0.5:
        out["拖链定段延伸"] = box((xl, DRV_X[0] - 230), y, (CHAIN_Z_FIX - CHAIN_H / 2, CHAIN_Z_FIX + CHAIN_H / 2))
    return out


def belt(x):
    """开口带：两端夹在小车上，Z −80 那条被小车分成两段（带头压在两块压板下面），回程带从 −92.7（电机）斜到 −97.4（惰轮），
    这里按整段包络画。"""
    near1 = box((IDLER_X, -18.5 + x), BELT_Y, (BELT_Z_NEAR - 0.7, BELT_Z_NEAR + 0.7))
    near2 = box((-17.5 + x, MOTOR_X), BELT_Y, (BELT_Z_NEAR - 0.7, BELT_Z_NEAR + 0.7))
    far = box((IDLER_X, MOTOR_X), BELT_Y, (IDLER_FAR - 0.7, BELT_Z_FAR + 0.7))
    return near1.union(near2).union(far)


def fasteners_moving():
    """第 3 轮评审 P1-08（漏建紧固件）：随小车走的螺钉按 ISO 4762 / 7380 实头画（头 + 杆），给整机扫描用。"""
    out = {}
    for x in BP_SCREWS[0]:   # 皮带压板 3 × M3×10：头 Ø5.5 × 3 在压板背面，杆到 Z −73.8
        z0 = BP_FACE_Z - BP_T
        out[f"压板螺钉{x:+.0f}"] = cyl_z(x, BP_SCREW_Y, z0 - 3.0, z0, 5.5).union(cyl_z(x, BP_SCREW_Y, z0, z0 + BP_SCREW_LEN, 3.0))
    for x, z in TAB_SCREWS:  # 连接块 2 × M3×20：头在后伸臂顶面 Y −45
        out[f"连接块螺钉{x:+.0f}"] = cyl_y(x, z, ARM_Y[1], ARM_Y[1] + 3.0, 5.5).union(cyl_y(x, z, ARM_Y[1] - 20.0, ARM_Y[1], 3.0))
    return out


def fasteners_static():
    out = {}
    for sg in (+1, -1):      # 缓冲座 2 × M5×12：头 Ø8.5 × 5
        x_face = (ARM_X[1] if sg > 0 else ARM_X[0]) + sg * STOP_X
        for dx in DS_SCREWS:
            x = x_face + sg * dx
            y0 = BASE_Y[1] + M5_UNDER_HEAD
            out[f"缓冲座螺钉{sg:+d}_{dx:.0f}"] = cyl_y(x, SLOT_ACC_Z, y0, y0 + 5.0, 8.5).union(cyl_y(x, SLOT_ACC_Z, y0 - 12.0, y0, 5.0))
    return out


PRINTED = {
    "小车转接板": carriage_plate,
    "皮带压板": belt_plate,
    "拖链连接块": chain_tab,
    "驱动座": drive_seat,
    "驱动座盖": drive_lid,
    "电机板": motor_plate,
    "惰轮座": idler_seat,
    "惰轮隔套": idler_spacer,
    "缓冲座_+X": lambda: damper_seat(+1),
    "缓冲座_-X": lambda: damper_seat(-1),
    "缓冲器定位规": damper_gauge,
    **{k: (lambda sg=v[0], kd=v[1]: locating_gauge(sg, kd)) for k, v in GAUGE_PARTS.items()},
    "限位凸轮_+X": lambda: limit_cam(+1),
    "限位凸轮_-X": lambda: limit_cam(-1),
    "开关支架_+X": lambda: switch_bracket(+1),
    "开关支架_-X": lambda: switch_bracket(-1),
    "小车锁块": lock_block,
}
QTY = {"惰轮隔套": 2}
# 不进总装（散件 / 装配工具）
LOOSE = ("小车锁块", "皮带压板", "惰轮隔套", "缓冲器定位规", *GAUGE_PARTS)


def sweep_positions():
    """−155…+155 每 5 mm，两端 140…160 每 1 mm（开关动作、缓冲器接触、硬止挡都在这里）。"""
    xs = set(range(-155, 156, 5))
    for v in range(140, 161):
        xs.add(v)
        xs.add(-v)
    return sorted(xs)


def roller_press(sign: int, x: float):
    """小车在 x 时，滚轮下沿离孔中心多少（凸轮把它往上推；没碰到凸轮 = FP）。"""
    xr = SW_ROLLER_X[sign] + x
    best = -1e9
    for i in range(81):
        X = xr - SW_ROLL_R + i * (2 * SW_ROLL_R / 80)
        y = cam_profile_y(sign, X)
        dx = X - xr
        yc = y + max(0.0, SW_ROLL_R ** 2 - dx * dx) ** 0.5
        best = max(best, yc)
    return min(SW_FP_MAX, SW_YH - (best - SW_ROLL_R))


def check(parts_static, verbose=True):
    """全行程检查移动件和固定件的干涉，外加三条规则：
    ① 滚轮在 |x| ≤ 160 内只碰斜面 / 平台（压得不比平台深 = 没碰到安装耳）；
    ② 标称动作位置 150 ± 0.3；③ 缓冲器只在 |x| ≥ 154.2 被压，压进量 ≤ 5.8（硬止挡先到）。
    求交失败算“未验证”，也记成错（第 2 轮评审：原来 continue 掉了）。"""
    bad = []
    stat = dict(parts_static)
    for name in ("驱动座", "驱动座盖", "电机板", "惰轮座", "缓冲座_+X", "缓冲座_-X", "限位凸轮_+X", "限位凸轮_-X"):
        stat[name] = PRINTED[name]()
    stat["驱动座扳手通道"] = drive_seat_tool_paths()
    stat["急停蘑菇头"] = estop_head()
    stat = {k: (v.val() if hasattr(v, "val") else v) for k, v in stat.items()}
    plate0 = carriage_plate()
    brk = {sg: switch_bracket(sg) for sg in (+1, -1)}
    body = {sg: switch_body(sg) for sg in (+1, -1)}
    bps = belt_plates_placed()
    tab0 = chain_tab()
    # 第 3 轮评审 P0-04：装配工具路径。皮带压板 3 颗 M3：头 Ø5.5 + 2.5 内六角扳手按 Ø6 圆柱，从压板背面往 −Z 40 mm，
    # 装压板时连接块还没装，所以只查转接板本身和压板以外的东西；连接块的 2 颗 M3×20 从上面（+Y）40 mm。
    plate_only = carriage_plate().val()
    for x in BP_SCREWS[0]:
        tp = cyl_z(x, BP_SCREW_Y, BP_FACE_Z - BP_T - 40.0, BP_FACE_Z - BP_T - 0.05, 6.0).val()
        v = tp.intersect(plate_only).Volume()
        if v > 1e-3:
            bad.append((0, f"压板螺钉 X{x} 工具路径", "小车转接板", round(v, 3)))
    for x, z in TAB_SCREWS:
        tp = cyl_y(x, z, ARM_Y[1] + 0.05, ARM_Y[1] + 40.0, 6.0).val()
        for nm, part in (("小车转接板", plate_only), ("电子舱包络", env_moving(0)["电子舱包络"].val()),
                         ("轴承座包络", env_moving(0)["轴承座包络"].val()), ("2020小车段", env_moving(0)["2020小车段"].val())):
            v = tp.intersect(part).Volume()
            if v > 1e-3:
                bad.append((0, f"连接块螺钉 X{x} 工具路径", nm, round(v, 3)))
    # 缓冲座螺钉：头 + 4 mm 内六角扳手按 Ø10 圆柱，从头顶往 +Y 40 mm，不许碰缓冲器（压到底时）和座自己
    for sg in (+1, -1):
        x_face = (ARM_X[1] if sg > 0 else ARM_X[0]) + sg * STOP_X
        for dx in DS_SCREWS:
            tp = cyl_y(x_face + sg * dx, SLOT_ACC_Z, BASE_Y[1] + M5_UNDER_HEAD + 0.05, BASE_Y[1] + M5_UNDER_HEAD + 40, 10.0).val()
            for nm, part in (("缓冲器", damper(sg, DAMP_USE).val()), ("缓冲座", PRINTED["缓冲座_+X" if sg > 0 else "缓冲座_-X"]().val()),
                             ("电机板", motor_plate().val()), ("驱动座", drive_seat().val()), ("驱动座盖", drive_lid().val()),
                             ("惰轮座", idler_seat().val())):
                v = tp.intersect(part).Volume()
                if v > 1e-3:
                    bad.append((sg, f"缓冲座螺钉 {dx} 工具路径", nm, round(v, 3)))
    for x in sweep_positions():
        mov = env_moving(x)
        mov["小车转接板"] = plate0.translate((x, 0, 0))
        for i, bp in enumerate(bps):
            mov[f"皮带压板{i + 1}"] = bp.translate((x, 0, 0))
        mov["拖链连接块"] = tab0.translate((x, 0, 0))
        for sg in (+1, -1):
            mov[f"开关支架{sg:+d}"] = brk[sg].translate((x, 0, 0))
            mov[f"开关{sg:+d}"] = body[sg].translate((x, 0, 0))
            mov[f"滚轮{sg:+d}"] = switch_roller(sg, roller_press(sg, x)).translate((x, 0, 0))
            mov[f"撞击钉{sg:+d}"] = strike_screw(sg).translate((x, 0, 0))
        st = dict(stat)
        for sg in (+1, -1):
            st[f"缓冲器{sg:+d}"] = damper(sg, max(0.0, min(DAMP_USE, sg * x - DAMP_CONTACT))).val()
        mov = {k: v.val() for k, v in mov.items()}
        for mk, mv in mov.items():
            for sk, sv in st.items():
                if sk == "MGN12导轨" and mk == "MGN12H":
                    continue
                if mk.startswith("滚轮") and sk.startswith("限位凸轮"):
                    continue      # 设计接触，用规则 ① 查
                if mk.startswith("撞击钉") and sk.startswith("缓冲器"):
                    continue      # 设计接触，用规则 ③ 查
                bb1, bb2 = mv.BoundingBox(), sv.BoundingBox()
                if (bb1.xmax < bb2.xmin or bb2.xmax < bb1.xmin or bb1.ymax < bb2.ymin or bb2.ymax < bb1.ymin
                        or bb1.zmax < bb2.zmin or bb2.zmax < bb1.zmin):
                    continue
                try:
                    v = mv.intersect(sv).Volume()
                except Exception:  # noqa: BLE001
                    bad.append((x, mk, sk, float("nan")))
                    continue
                if v > 1e-3:
                    bad.append((x, mk, sk, round(v, 3)))
        for sg in (+1, -1):
            if sg * x <= STOP_X:
                p = roller_press(sg, x)
                if p < CAM_PRESS - 0.01:
                    bad.append((x, f"滚轮{sg:+d}", "压得比平台深（碰到耳朵）", p))
    for sg in (+1, -1):
        trip = None
        for i in range(2600, 3300):
            xx = i * 0.05
            if roller_press(sg, sg * xx) <= SW_OP - SW_OF / LEAF_K + 1e-9:
                trip = xx
                break
        lo, hi = trip_window()
        if trip is None or not (SW_NOM - 0.3 <= trip <= SW_NOM + 0.3):
            bad.append((sg, "开关动作位置", f"{trip}", 0.0))
        elif verbose:
            print(f"开关 {sg:+d}：标称动作 {trip:.2f} mm（OP ± 0.8、打印 ± 0.3 → {lo:.1f}…{hi:.1f}）")
        # 平台上（|x| 153…160）压到多少
        if verbose:
            print(f"  平台上滚轮离孔中心 {roller_press(sg, sg * 156):.2f}（设计 {CAM_PRESS}）；|x| = 160 时 {roller_press(sg, sg * 160):.2f}")
    # 规则 ③（第 3 轮评审 P1-08：原来只是跳过撞击钉 ↔ 缓冲器这一对，没有单独查）：|x| ≤ 160 内缓冲器压进量 ≤ 行程 6 − 0.2，
    # 且只有 |x| ≥ 154.2 才被压；硬止挡（160）时后伸臂端面正好到墙面，撞击钉头在墙上的 Ø7 沉孔里。
    for sg in (+1, -1):
        for xx in (150.0, 154.0, 154.2, 157.0, 160.0):
            tip_x = (ARM_X[1] if sg > 0 else ARM_X[0]) + sg * xx + sg * STRIKE_H     # 撞击钉头顶
            rod_x = (ARM_X[1] if sg > 0 else ARM_X[0]) + sg * STOP_X - sg * DAMP_PROUD  # 顶杆自由时的端面
            stroke = max(0.0, sg * (tip_x - rod_x))
            if stroke > 6.0 - 0.2 + 1e-9 or (xx < DAMP_CONTACT - 1e-9 and stroke > 1e-9):
                bad.append((sg * xx, "缓冲器压进量", f"{stroke:.2f}", 0.0))
    v = plate0.val().intersect(env_moving(0)["电子舱包络"].val()).Volume()
    if v > 1e-3:
        bad.append((0, "小车转接板", "电子舱包络", v))
    if verbose:
        for b in bad[:60]:
            print("干涉: x=%4s  %s ↔ %s  %s" % (b[0], b[1], b[2], b[3]))
        print("干涉检查：%d 处（%d 个位置）" % (len(bad), len(sweep_positions())))
    return bad


def export():
    os.makedirs(os.path.join(HERE, "STL"), exist_ok=True)
    asm = cq.Assembly(name="导轨_总装_v1")
    for name, fn in PRINTED.items():
        s = fn()
        q = QTY.get(name, 1)
        fn_ = f"{name}_v1.stl" if q == 1 else f"{name}_x{q}_v1.stl"
        cq.exporters.export(s, os.path.join(HERE, "STL", fn_), tolerance=0.02, angularTolerance=0.1)
        if name not in LOOSE:
            asm.add(s, name=name)
        print(f"{name}: {s.val().Volume() / 1000:.1f} cm³, 约 {s.val().Volume() / 1000 * 1.2:.0f} g")
    for k, v in env_static().items():
        asm.add(v, name=k)
    for k, v in env_moving(0).items():
        asm.add(v, name=k)
    asm.add(belt(0), name="GT2同步带")
    for i, bp in enumerate(belt_plates_placed()):
        asm.add(bp, name=f"皮带压板{i + 1}")
    for sg in (+1, -1):
        asm.add(damper(sg), name=f"RB0806缓冲器{sg:+d}")
        asm.add(switch_body(sg), name=f"SS-01GL2_{sg:+d}")
        asm.add(switch_roller_free(sg), name=f"开关滚轮{sg:+d}")
    asm.save(os.path.join(HERE, "导轨_总装_v1.step"))


if __name__ == "__main__":
    import sys
    export()
    bad = check(env_static())
    # 第 3 轮评审 P1-08：结果写成文件（带本脚本的哈希），整机报告读它，不再写常量“0 处”；有问题就非零退出
    import hashlib, json
    json.dump({"problems": len(bad), "positions": len(sweep_positions()),
               "rail_v1_sha1": hashlib.sha1(open(__file__, "rb").read()).hexdigest()},
              open(os.path.join(HERE, "rail_check.json"), "w"), indent=1)
    sys.exit(1 if bad else 0)
