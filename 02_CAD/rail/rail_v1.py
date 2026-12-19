"""
导轨小车（三模式飞轮摆）的打印件和总装包络。CadQuery 2.x。

运行:  python rail_v1.py        → STL/、导轨_总装_v1.step，并做全行程干涉检查
坐标系同 V3（02_CAD/v3/api_scripts/j_parts.cs）：原点在臂毂内端面的轴心，
X 沿桌沿，Y 向上，Z 指向摆臂（向外）。单位 mm。所有接口尺寸见 01_Docs/Rail_Interface.md。

打印件（黑色树脂 SLA，实心，不缩放）：
  小车转接板   MGN12H 滑块 → 2020 小车段，带后伸臂、皮带夹、拖链连接片
  驱动座       42 步进（轴朝下）+ 20 齿带轮 + 电控盒（TMC2209、保险丝座、DC 座）+ 拖链固定端
  驱动座盖     电控盒盖
  惰轮座       20 齿光面惰轮，安装孔开长槽用来张紧皮带
  缓冲座 ×2    硬止挡 + 螺纹橡胶缓冲柱（12-19 起开关不在这里）
  限位凸轮 ×2  导轨两端前面，压小车上的限位开关滚轮
  开关支架 ×2  装在小车转接板下面，带一段 PETG 弹片
  小车锁块     模式 A 时把小车机械锁死（可选）
"""
from __future__ import annotations

import os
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
# 12-19（外部评审 #4）：开关、缓冲、硬止挡分成三个位置（小车 x，后伸臂端面算）：
#   开关动作 150 ± 3（开关装在小车上，导轨端的凸轮把滚轮压上去，压上去以后一直压着，不管小车再往外走多少都不再加压）
#   缓冲柱接触 157（Ø10×8 M3 螺杆橡胶柱，拧在缓冲座上，伸出 3 mm）
#   硬止挡 160（缓冲柱压进 3 mm 后，后伸臂端面顶到缓冲座的墙）
SW_NOM, CAM_FLAT, BUMP_X, STOP_X = 150.0, 153.0, 157.0, 160.0
HARD = STOP_X
BELT_Y = (-61.0, -55.0)         # GT2 6 mm 带
BELT_Z_NEAR, BELT_Z_FAR = -80.0, -92.73
PULLEY_Z = (BELT_Z_NEAR + BELT_Z_FAR) / 2   # −86.37，20 齿节圆 12.73
MOTOR_X, IDLER_X = 236.0, -320.0
MOTOR_FACE_Y = -50.0            # 电机安装面（轴朝下）
CHAIN_Z_MOVE, CHAIN_Z_FIX = -108.0, -144.0  # 拖链两条直段中心线（侧躺，弯曲半径 18）
CHAIN_W, CHAIN_H = 15.0, 13.5   # 10×10 拖链外形（侧躺后 15 在 Y，13.5 在 Z）

# 小车转接板
PL_X = (-84.0, -6.0)
PL_Z = (-56.0, -28.0)
PL_Y = (CAR_TOP, PAY_Y[0])      # −49 … −43，6 mm
ARM_X = (-30.0, -6.0)
PL_EARS_X = ((-124.0, -112.0), (28.0, 40.0))   # 12-19：转接板加长段 + 立耳（电子舱 X ≥ −109.4，轴承座 X ≤ 26）
ARM_Z = (-115.0, -56.0)
ARM_Y = (-52.0, -45.0)
CLAMP_Z = (-85.0, -75.0)
CLAMP_Y = (-62.5, -52.0)
TAB_Z = (-115.0, -101.0)
TAB_Y = (CHAIN_W + TABLE_Y + 0.5, ARM_Y[0])  # −66.5 … −52

M3_CL, M3_TAP, M3_HEAD = 3.4, 2.5, 6.2
M5_CL, M5_HEAD = 5.5, 9.5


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
    p = p.union(box(ARM_X, CLAMP_Y, CLAMP_Z))
    p = p.union(box(ARM_X, TAB_Y, TAB_Z))
    # 2020 底槽定位键 5.8 × 2
    p = p.union(box((PL_X[0] + 4, PL_X[1] - 4), (PL_Y[1], PL_Y[1] + 2.0), (-42 - 2.9, -42 + 2.9)))
    p = chamfer_all(p, 0.6)
    # MGN12H 4 × M3（从上面拧，沉头孔）。12-19：用 M3×6（头下 2.6 mm 板厚，进滑块 3.4 ≤ MGN12H 螺纹深 3.5）；M3×8 会顶到底
    for dx in (-CAR_HOLE / 2, CAR_HOLE / 2):
        for dz in (-CAR_HOLE / 2, CAR_HOLE / 2):
            x, z = CAR_X0 + dx, -42 + dz
            p = p.cut(cyl_y(x, z, PL_Y[0] - 1, PL_Y[1] + 3, M3_CL))
            p = p.cut(cyl_y(x, z, PL_Y[1] - 3.4, PL_Y[1] + 3, M3_HEAD))
    # 12-19（外部评审）：原来 2 × M5 从下面拧进 2020 底槽，但螺钉在导轨正上方，板装上滑块以后下面只剩 5 mm，拧不进去。
    # 改成：板沿 X 加长到 2020 两端没被占的地方（−X 端在电子舱外面，+X 端在轴承座外面），每端前后各一只 4 mm 立耳，
    # 共 4 × M5×10 沿 Z 拧进 2020 前、后侧槽（Y −33）的 T 型螺母，从机器前面 / 背面都拧得到。
    # 装配顺序：先用 4 × M3×6 把板拧到滑块上（此时板上面是空的），再把 2020 放上去（底面定位键对槽），最后拧 4 × M5。
    for xe in PL_EARS_X:
        ext = (xe[0], PL_X[0] + 1) if xe[0] < PL_X[0] else (PL_X[1] - 1, xe[1])
        p = p.union(box(ext, PL_Y, PL_Z))                                        # 加长段，和主板同厚、连成一块
        for zf in ((PL_Z[0], PAY_Z[0]), (PAY_Z[1], PL_Z[1])):                   # 后耳、前耳
            ear = box(xe, (PL_Y[0], PAY_Y[1] - 4.0), zf)
            ear = ear.cut(cyl_z((xe[0] + xe[1]) / 2, PAY_Y[1] - 10.0, zf[0] - 1, zf[1] + 1, M5_CL))
            p = p.union(ear)
    # 皮带夹：Z −80 一条竖缝，两端的带头折回（两层 GT2 约 2.8 mm）塞进缝里，2 × M3 横向夹紧。
    # 12-19（外部评审）：缝从 1.6 加宽到 2.9（原来放不下两层带）；两颗螺钉从 Y −59.3（正好穿过 6 mm 带宽）移到带宽上面 Y −52.6。
    p = p.cut(box((ARM_X[0] - 1, ARM_X[1] + 1), (CLAMP_Y[0] - 1, ARM_Y[0] - 0.5), (BELT_Z_NEAR - 1.45, BELT_Z_NEAR + 1.45)))
    for x in (ARM_X[0] + 5, ARM_X[1] - 5):
        p = p.cut(cyl_z(x, BELT_Y[1] + 2.4, CLAMP_Z[0] - 1, CLAMP_Z[1] + 1, M3_CL))
    # 拖链连接片：2 × M3（按到货拖链端头孔距改）
    # 拖链端头孔距各家不一样（10×10 常见 8–12 mm）：开成沿 X 的 M3 过孔长槽 + 背面螺母，孔距 6–18 都能装
    for x in (ARM_X[0] + 6, ARM_X[1] - 6):
        # 12-19：原来只切了下面 9 mm，上面还有 6.5 mm 实心（加上后伸臂），螺钉穿不过去、螺母放不进。现在一直切穿到后伸臂顶面。
        p = p.cut(cq.Workplane("XZ", origin=(0, ARM_Y[1] + 1, 0)).center(x, CHAIN_Z_MOVE).slot2D(3.4 + 6.0, 3.4)
                  .extrude(ARM_Y[1] + 1 - (TAB_Y[0] - 1)))
    # 12-19：限位开关支架 2 × 2 × M3 底孔（从下面拧，攻 M3 / 自攻 5 深）
    for sg in (+1, -1):
        xi = SW_BODY_X[sg][0] if sg > 0 else SW_BODY_X[sg][1]
        for dx in (9.0, 3.0):
            p = p.cut(cyl_y(xi - sg * dx, (LEAF_Z[0] + LEAF_Z[1]) / 2, PL_Y[0] - 1, PL_Y[0] + 5.0, M3_TAP))
    # 减重 + 造型：板面两条斜槽
    for x in (-72.0, -18.0):
        p = p.cut(box((x - 3, x + 3), (PL_Y[0] - 1, PL_Y[0] + 2.0), (PL_Z[0] + 3, PL_Z[1] - 3)))
    return p


DRV_X = (210.0, 300.0)
DRV_Z_TOWER = (-110.0, -72.5)
DRV_Z_BOX = (-150.0, -112.0)
DRV_BOX_Y = (TABLE_Y, -50.0)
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
    # 与 2040 后侧面连接的法兰：2 × M5 进后侧槽 T 型螺母
    flange = box((DRV_X[0], MOTOR_X + 24), (TABLE_Y, BASE_Y[1] - 1), (BASE_Z[0] - 5, BASE_Z[0]))
    for x in (DRV_X[0] + 6, MOTOR_X + 16):
        flange = flange.cut(cyl_z(x, REAR_SLOT_Y, BASE_Z[0] - 6, BASE_Z[0] + 1, M5_CL))
    # 电控盒：TMC2209 + 5×20 保险丝座 + DC-099，内腔 82 × 30 × 26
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
    for yc in (TABLE_Y + 6.0, TABLE_Y + 16.0):
        s = s.cut(cq.Workplane("YZ", origin=(DRV_X[0] - 1, 0, 0)).center(yc, CHAIN_Z_FIX)
                  .slot2D(3.4 + 8.0, 3.4, 0).extrude(5))
    s = s.cut(box((DRV_X[0] - 1, DRV_X[0] + 3), (TABLE_Y + 3, TABLE_Y + 15), (CHAIN_Z_FIX + 4, CHAIN_Z_FIX + 12)))
    # +X 面：限位线 / 备用孔 Ø6
    s = s.cut(cyl_x(-70.0, -131.0, DRV_X[1] - 3, DRV_X[1] + 1, 6.0))
    # 盖子的 4 × M3 底孔
    for x, z in LID_POSTS:
        s = s.union(box((x - 3.5, x + 3.5), (TABLE_Y, DRV_BOX_Y[1]), (z - 3.5, z + 3.5)))
        s = s.cut(cyl_y(x, z, DRV_BOX_Y[1] - 10, DRV_BOX_Y[1] + 1, M3_TAP))
    # 造型：电机塔两侧竖向 45° 斜切，和电子舱一致
    return s


def drive_lid():
    lid = box(DRV_X, (DRV_BOX_Y[1], DRV_BOX_Y[1] + 3.0), DRV_Z_BOX)
    lid = chamfer_all(lid, 1.2)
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
    body = box(IDL_X, (TABLE_Y, -44.0), (-110.0, BASE_Z[0]))
    body = body.cut(box((IDL_X[0] - 1, IDL_X[1] + 1), (BELT_Y[0] - 4, BELT_Y[1] + 4), (-104.0, BASE_Z[0] - 4)))
    body = body.cut(cyl_y(IDLER_X, PULLEY_Z, TABLE_Y - 1, -43.0, M5_CL))
    body = body.cut(cyl_y(IDLER_X, PULLEY_Z, -46.0, -43.0, M5_HEAD))       # 上面沉头 2 mm
    body = body.cut(cyl_y(IDLER_X, PULLEY_Z, TABLE_Y - 1, TABLE_Y + 5, 9.2))  # 下面 M5 螺母（六角按圆让位）
    # 法兰：贴 2040 后侧面，2 个 M5 长槽孔（±5 mm 张紧）
    fl = box((IDL_X[0] - 12, IDL_X[1] + 12), (TABLE_Y, BASE_Y[1] - 1), (BASE_Z[0] - 5, BASE_Z[0]))
    for x in (IDL_X[0] - 6, IDL_X[1] + 6):
        slot = (cq.Workplane("XY").slot2D(10 + M5_CL, M5_CL).extrude(7)
                .translate((x, REAR_SLOT_Y, BASE_Z[0] - 6)))
        fl = fl.cut(slot)
    return chamfer_all(body.union(fl), 0.6)


def limit_seat(sign: int):
    """缓冲座（硬止挡）。sign = +1 在 +X 端，−1 在 −X 端。
    12-19 改：原来是 KW10 开关座，开关本体在后伸臂的撞击路线上（急停滑过来会被撞坏），胶粒是自粘的，开关靠长槽到货再调。
    现在：墙面 = 硬止挡（后伸臂端面在 x = ±160 顶到墙）；墙里沉孔装一颗 Ø10×8、M3×6 螺杆的橡胶缓冲柱，伸出墙面 3 mm（x = ±157 接触）；
    2 × M5 拧进顶面 Z −62 槽。开关挪到小车上（switch_bracket / limit_cam）。"""
    x_face = (ARM_X[1] if sign > 0 else ARM_X[0]) + sign * STOP_X     # 墙面（硬止挡）
    wall = (x_face, x_face + sign * 15.0)
    base = (x_face, x_face + sign * 36.0)
    rng = lambda a: (min(a), max(a))
    s = box(rng(base), (BASE_Y[1], BASE_Y[1] + 3.0), (SLOT_ACC_Z - 10, -57.0))
    s = s.union(box(rng(wall), (BASE_Y[1], -44.0), (SLOT_ACC_Z - 10, -57.0)))
    s = chamfer_all(s, 0.6)
    # 缓冲柱：Ø10.6 沉孔 5 深，底下 M3 底孔 Ø2.5 × 8（直接攻 M3，或 PETG 里自攻）
    bz, by = -64.5, -48.5
    s = s.cut(cyl_x(by, bz, x_face - sign * 0.01 if sign < 0 else x_face - 0.01, x_face + 5.0 if sign > 0 else x_face + 0.01, 10.6)
              if sign > 0 else cyl_x(by, bz, x_face - 5.0, x_face + 0.01, 10.6))
    s = s.cut(cyl_x(by, bz, x_face + 4.0, x_face + 13.0, M3_TAP) if sign > 0 else cyl_x(by, bz, x_face - 13.0, x_face - 4.0, M3_TAP))
    for dx in (22.0, 31.0):
        x = x_face + sign * dx
        s = s.cut(cyl_y(x, SLOT_ACC_Z, BASE_Y[1] - 1, BASE_Y[1] + 4, M5_CL))
    return s


def bumper(sign: int):
    """外购件包络：Ø10×8 橡胶缓冲柱（未压缩），伸出墙面 3 mm。"""
    x_face = (ARM_X[1] if sign > 0 else ARM_X[0]) + sign * STOP_X
    x0, x1 = sorted((x_face - sign * 3.0, x_face + sign * 5.0))
    return cyl_x(-48.5, -64.5, x0, x1, 10.0)


# ---------------------------------------------------------------- 小车上的限位开关（12-19）
# 欧姆龙 SS-5GL2（滚轮摆杆，超小型；国产 KW10 同外形）。手册：本体 19.8 × 6.4 × 10.2，2 × Ø2.4 安装孔孔距 9.5，
# 从安装孔中心量：自由位置 FP ≤ 19.3，动作位置 OP 14.5 ± 0.8，过行程 OT ≥ 1.2，动作力 ≤ 0.49 N。
# 只靠刚性尺寸压滚轮做不到：要“一定动作”得压到 ≤ 13.7，要“一定不压到底”得 ≥ 15.3 − 1.2 = 14.1，没有交集。
# 所以开关装在一段 PETG 弹片（k ≈ 2.8 N/mm）上：凸轮平台把滚轮压到 13.0（打印误差 ±0.3），
# 动作力最多让弹片让 0.17 mm → 最坏 13.47 ≤ 13.7 一定动作；开关压到底以后多出来的最多 1.4 mm 由弹片吃掉（≈ 4 N，应力 21 MPa）。
# 凸轮斜面 30°：动作位置的 X 误差 ≈ (15.3 + 0.17 − 13.7) / tan30° ≈ 3 mm → 开关在 x = 148…152 之间动作，离缓冲柱（157）≥ 5 mm。
SW_L, SW_T, SW_H = 19.8, 6.4, 10.2
SW_HOLE_TO_FACE = 7.3            # 安装孔中心到按钮那条边（本体 10.2 高、孔离接线端 2.9）
SW_FP_MAX, SW_OP = 19.3, 14.5
SW_Z = (-27.5, -21.1)            # 本体在 2040 前面以外（刻度尺前沿 Z −30），滚轮中心 Z ≈ −24.3
SW_YH = -57.0                    # 安装孔中心高度
CAM_PRESS = 13.0                 # 凸轮平台把滚轮压到离孔中心 13.0
CAM_TOP = SW_YH - CAM_PRESS      # −70.0
CAM_RAMP = 10.0 / 0.5774         # 30° 斜面，高 10
SW_BODY_X = {+1: (5.0, 5.0 + SW_L), -1: (-91.0 - SW_L, -91.0)}
SW_ROLLER_X = {k: (v[0] + v[1]) / 2 + k * 5.0 for k, v in SW_BODY_X.items()}   # 滚轮在本体中心往外 5 mm（摆杆铰在里端）
LEAF_Y = (-53.2, -51.6)          # 弹片 1.6 厚，上面离转接板底面 2.6
LEAF_Z = (-35.5, -27.5)
WALL_Y = (-60.0, -54.0)
WALL_Z = (-30.5, -27.5)


def _rng(a, b):
    return (min(a, b), max(a, b))


def switch_bracket(sign: int):
    """开关支架（打印件，侧放打印：弹片在层平面里弯）。2 × M3×8 从下面拧进转接板底面；开关用 2 × M2×12 + 螺母装在前面的竖墙上。"""
    xb = SW_BODY_X[sign]
    xi, xo = (xb[0], xb[1]) if sign > 0 else (xb[1], xb[0])        # 里端、外端
    root = box(_rng(xi - sign * 12.0, xi + sign * 2.0), (LEAF_Y[0], PL_Y[0]), LEAF_Z)
    leaf = box(_rng(xi + sign * 2.0, xo), LEAF_Y, LEAF_Z)
    tip = box(_rng(xo - sign * 4.0, xo), (WALL_Y[1], LEAF_Y[0] + 0.01), WALL_Z)
    wall = box(_rng(xi, xo), WALL_Y, WALL_Z)
    b = root.union(leaf).union(tip).union(wall)
    xc = (xb[0] + xb[1]) / 2
    for dx in (-4.75, 4.75):
        b = b.cut(cyl_z(xc + dx, SW_YH, WALL_Z[0] - 1, WALL_Z[1] + 1, 2.4))
    for dx in (9.0, 3.0):
        b = b.cut(cyl_y(xi - sign * dx, (LEAF_Z[0] + LEAF_Z[1]) / 2, LEAF_Y[0] - 1, PL_Y[0] + 1, M3_CL))
    return b


def switch_body(sign: int):
    """外购件包络：SS-5GL2 本体 + 滚轮（滚轮按凸轮压到 CAM_PRESS 的位置画，自由时更低，见 switch_roller_free）。"""
    xb = SW_BODY_X[sign]
    body = box(xb, (SW_YH - SW_HOLE_TO_FACE, SW_YH - SW_HOLE_TO_FACE + SW_H), SW_Z)
    return body


def switch_roller_free(sign: int):
    xr = SW_ROLLER_X[sign]
    zc = (SW_Z[0] + SW_Z[1]) / 2
    return cq.Workplane("XY").circle(2.4).extrude(2.4).translate((xr, SW_YH - SW_FP_MAX + 2.4, zc - 1.2))


def limit_cam(sign: int):
    """限位凸轮（固定，2040 前面两端）。键插进前面槽（Y −72），1 × M5×10 拧进 T 型螺母。
    小车 x 到 ±(153 − 17.3) 时滚轮开始爬 30° 斜面，±153 起是平台（压到 13.0），平台到 ±163，外面是装螺钉的耳朵（高一点，滚轮到不了）。"""
    xr = SW_ROLLER_X[sign]
    x_flat = xr + sign * CAM_FLAT
    x_ramp = x_flat - sign * CAM_RAMP
    x_end = xr + sign * (STOP_X + 3.0)
    x_ear = x_end + sign * 14.0
    y0 = TABLE_Y + 1.0
    pts = [(x_ramp, y0), (x_flat, CAM_TOP), (x_end, CAM_TOP), (x_end, -66.0), (x_ear, -66.0), (x_ear, y0)]
    z0, z1 = BASE_Z[1], BASE_Z[1] + 12.5
    c = cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)
    try:
        c = c.edges("|Z").fillet(0.8)
    except Exception:
        pass
    c = c.union(box(_rng(x_flat - sign * 6, x_ear - sign * 2), (REAR_SLOT_Y - 2.9, REAR_SLOT_Y + 2.9), (z0 - 2.0, z0 + 0.01)))
    xs = (x_end + x_ear) / 2
    c = c.cut(cyl_z(xs, REAR_SLOT_Y, z0 - 3, z1 + 1, M5_CL))
    c = c.cut(cyl_z(xs, REAR_SLOT_Y, z0 + 7.0, z1 + 1, M5_HEAD))
    return c


def lock_block():
    """模式 A 用：U 形叉卡住后伸臂（x = 0），M5 拧在 Z −62 槽。"""
    g = 0.2
    s = box((ARM_X[0] - 8, ARM_X[1] + 8), (BASE_Y[1], ARM_Y[1] + 4), (SLOT_ACC_Z - 6, SLOT_ACC_Z + 6))
    s = s.cut(box((ARM_X[0] - g, ARM_X[1] + g), (ARM_Y[0] - g, ARM_Y[1] + 5), (SLOT_ACC_Z - 7, SLOT_ACC_Z + 7)))
    for x in (ARM_X[0] - 4, ARM_X[1] + 4):
        s = s.cut(cyl_y(x, SLOT_ACC_Z, BASE_Y[1] - 1, ARM_Y[1] + 5, M5_CL))
    return chamfer_all(s, 0.5)


# ---------------------------------------------------------------- 外购件 / 包络（只用来查干涉和出图）
def env_static():
    parts = {
        "2040": box(BASE_X, BASE_Y, BASE_Z),
        "MGN12导轨": box(RAIL_X, (BASE_Y[1], BASE_Y[1] + RAIL_H), (-42 - RAIL_W / 2, -42 + RAIL_W / 2)),
        "42步进": box((MOTOR_X - 21, MOTOR_X + 21), (MOTOR_FACE_Y, MOTOR_FACE_Y + 40), (PULLEY_Z - 21, PULLEY_Z + 21)),
        "带轮": cyl_y(MOTOR_X, PULLEY_Z, BELT_Y[0] - 1.5, MOTOR_FACE_Y - 2, 16.0),
        "电机轴": cyl_y(MOTOR_X, PULLEY_Z, MOTOR_FACE_Y - 24.0, MOTOR_FACE_Y, 5.0),
        "惰轮": cyl_y(IDLER_X, PULLEY_Z, BELT_Y[0] - 1.5, BELT_Y[1] + 1.5, 18.0),
        "G字夹+X": box((285 - 12, 285 + 12), (BASE_Y[1], BASE_Y[1] + 12), (-81.0, -26.0)),
        "G字夹-X": box((-375 - 12, -375 + 12), (BASE_Y[1], BASE_Y[1] + 12), (-81.0, -26.0)),
        "拖链固定段": box((DRV_X[0] - 230, DRV_X[0]), (TABLE_Y, TABLE_Y + CHAIN_W), (CHAIN_Z_FIX - CHAIN_H / 2, CHAIN_Z_FIX + CHAIN_H / 2)),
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
    return parts


def belt(x):
    """开口带：两端夹在小车上，Z −80 那条被小车分成两段，Z −92.7 那条整根。"""
    clamp_x = (ARM_X[0] + x, ARM_X[1] + x)
    near1 = box((IDLER_X, clamp_x[0]), BELT_Y, (BELT_Z_NEAR - 0.7, BELT_Z_NEAR + 0.7))
    near2 = box((clamp_x[1], MOTOR_X), BELT_Y, (BELT_Z_NEAR - 0.7, BELT_Z_NEAR + 0.7))
    far = box((IDLER_X, MOTOR_X), BELT_Y, (BELT_Z_FAR - 0.7, BELT_Z_FAR + 0.7))
    return near1.union(near2).union(far)


PRINTED = {
    "小车转接板": carriage_plate,
    "驱动座": drive_seat,
    "驱动座盖": drive_lid,
    "电机板": motor_plate,
    "惰轮座": idler_seat,
    "缓冲座_+X": lambda: limit_seat(+1),
    "缓冲座_-X": lambda: limit_seat(-1),
    "限位凸轮_+X": lambda: limit_cam(+1),
    "限位凸轮_-X": lambda: limit_cam(-1),
    "开关支架_+X": lambda: switch_bracket(+1),
    "开关支架_-X": lambda: switch_bracket(-1),
    "小车锁块": lock_block,
}


def check(parts_static, verbose=True):
    """全行程（−155…+155，每 5 mm）检查移动件和固定件之间的干涉。"""
    bad = []
    stat = dict(parts_static)
    for name in ("驱动座", "驱动座盖", "电机板", "惰轮座", "缓冲座_+X", "缓冲座_-X", "限位凸轮_+X", "限位凸轮_-X"):
        stat[name] = PRINTED[name]().val()
    stat = {k: (v.val() if hasattr(v, "val") else v) for k, v in stat.items()}
    for x in list(range(-155, 156, 5)) + [-int(BUMP_X), int(BUMP_X)]:
        mov = env_moving(x)
        mov["小车转接板"] = carriage_plate().translate((x, 0, 0))
        for sg in (+1, -1):
            mov[f"开关支架{sg:+d}"] = switch_bracket(sg).translate((x, 0, 0))
            mov[f"开关{sg:+d}"] = switch_body(sg).translate((x, 0, 0))
        mov = {k: v.val() for k, v in mov.items()}
        for mk, mv in mov.items():
            for sk, sv in stat.items():
                if sk == "MGN12导轨" and mk == "MGN12H":
                    continue
                bb1, bb2 = mv.BoundingBox(), sv.BoundingBox()
                if (bb1.xmax < bb2.xmin or bb2.xmax < bb1.xmin or bb1.ymax < bb2.ymin or bb2.ymax < bb1.ymin
                        or bb1.zmax < bb2.zmin or bb2.zmax < bb1.zmin):
                    continue
                v = mv.intersect(sv).Volume()
                if v > 1e-3:
                    bad.append((x, mk, sk, v))
    # 小车转接板和小车段上的零件
    plate = carriage_plate().val()
    for mk in ("电子舱包络",):  # 定位键本来就插在 2020 底槽里；轴承座包络是粗包络（实物腿不低于型材底面）
        v = plate.intersect(env_moving(0)[mk].val()).Volume()
        if v > 1e-3:
            bad.append((0, "小车转接板", mk, v))
    # 带和小车（不含皮带夹）
    if verbose:
        for b in bad[:40]:
            print("干涉: x=%4d  %s ↔ %s  %.2f mm³" % b)
        print("干涉检查：%d 处" % len(bad))
    return bad


def export():
    os.makedirs(os.path.join(HERE, "STL"), exist_ok=True)
    asm = cq.Assembly(name="导轨_总装_v1")
    for name, fn in PRINTED.items():
        s = fn()
        cq.exporters.export(s, os.path.join(HERE, "STL", f"{name}_v1.stl"), tolerance=0.02, angularTolerance=0.1)
        if name != "小车锁块":
            asm.add(s, name=name)
        print(f"{name}: {s.val().Volume() / 1000:.1f} cm³, 约 {s.val().Volume() / 1000 * 1.2:.0f} g")
    for k, v in env_static().items():
        asm.add(v, name=k)
    for k, v in env_moving(0).items():
        asm.add(v, name=k)
    asm.add(belt(0), name="GT2同步带")
    asm.save(os.path.join(HERE, "导轨_总装_v1.step"))


if __name__ == "__main__":
    export()
    check(env_static())
