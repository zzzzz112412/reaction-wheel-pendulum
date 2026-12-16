"""保底版（全成品件 + 激光切割金属板，不用 3D 打印）的三个激光切割件。

运行：python fallback_parts.py
输出（同目录）：
  DXF/保底_飞轮_D{D}_304_t2.dxf      飞轮，304 不锈钢 2 mm
  DXF/保底_摆臂_5052_t4.dxf           摆臂，5052 铝 4 mm
  DXF/保底_后立板_5052_t3.dxf         后立板（摆角 AS5600 + V4 板），5052 铝 3 mm
  STEP/*.step                         同样的零件（3D，给店家或自己看）
  mass_props.json                     质量、绕各自转轴/摆轴的转动惯量（仿真 01_Docs/calc/fallback_sim.py 读这个）

坐标约定（和 01_Docs/Fallback_Minimal.md 第 3 节一致）：
  X 沿桌沿，Y 向上（桌面 Y = 0），Z 朝桌外（2040 前面 Z = 0，型材伸出桌沿 10 mm，所以桌面前沿在 Z = −10）。
  摆轴在 X = 0、Y = 35（2040 平放高 20 + KP08 中心高 15），沿 Z。
所有已知尺寸都来自公开规格：KP08（h 15 / a 55 / e 42 / b 13 / 内圈宽 11.5 / 底厚 5）、
2208 底座 M3 孔距 16/19（灯哥 V4 倒立摆安装图解）、灯哥 AS5600 小板同一个 16/19 孔位、
V4 板 50 × 50 孔距 46、2208 转子顶面 3 × M2（和主方案飞轮 V4 一样用径向长孔 r 5.6–7.2 兼容各批次）。
不确定的地方一律开长孔，到货不用量。
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import cadquery as cq
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.gp import gp_Ax1, gp_Pnt, gp_Dir

HERE = Path(__file__).parent
RHO_304 = 7930.0
RHO_AL = 2680.0

# ---------------------------------------------------------------------------
# 摆臂：5052 铝 4 mm。局部坐标：摆轴 (0, 0)，电机中心 (L, 0)。
# ---------------------------------------------------------------------------
ARM_L = 120.0
ARM_T = 4.0
ARM_W = 18.0
ARM_R_PIVOT = 15.0
ARM_R_MOTOR = 17.0


def slot(x0, y0, x1, y1, w):
    """两点之间、宽 w 的长圆孔（2D Workplane）。"""
    L = math.hypot(x1 - x0, y1 - y0)
    ang = math.degrees(math.atan2(y1 - y0, x1 - x0))
    return (cq.Workplane("XY").center((x0 + x1) / 2, (y0 + y1) / 2)
            .transformed(rotate=(0, 0, ang)).slot2D(L + w, w))


def arm(t=ARM_T):
    body = (cq.Workplane("XY").circle(ARM_R_PIVOT).extrude(t)
            .union(cq.Workplane("XY").center(ARM_L, 0).circle(ARM_R_MOTOR).extrude(t))
            .union(cq.Workplane("XY").center(ARM_L / 2, 0).rect(ARM_L, ARM_W).extrude(t)))
    cuts = []
    # 摆轴端：中心 Ø8.5（轴可以从臂前面穿出来，不用卡长度）+ 4 条径向长孔给法兰联轴器的 4 × M3（孔心距 15–19 都能装）
    cuts.append(cq.Workplane("XY").circle(4.25).extrude(t))
    for a in (45, 135, 225, 315):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        cuts.append(slot(7.5 * c, 7.5 * s, 9.5 * c, 9.5 * s, 3.4).extrude(t))
    # 电机端：2208 底座 4 × M3，孔距 16（沿臂）和 19（横向）；中心 Ø10 减重/过线
    for (dx, dy) in ((8, 0), (-8, 0), (0, 9.5), (0, -9.5)):
        cuts.append(cq.Workplane("XY").center(ARM_L + dx, dy).circle(1.7).extrude(t))
    cuts.append(cq.Workplane("XY").center(ARM_L, 0).circle(5.0).extrude(t))
    # 中段减重长孔，兼作扎带孔（电机线、编码器线沿臂走）
    cuts.append(slot(26, 0, 94, 0, 8.0).extrude(t))
    for c in cuts:
        body = body.cut(c)
    return body


# ---------------------------------------------------------------------------
# 飞轮：304 不锈钢 2 mm。外圈 + 4 根辐条 + 轮毂，局部坐标原点 = 转子中心。
# ---------------------------------------------------------------------------
FW_RIM_W = 10.0
FW_HUB_R = 12.0
FW_SPOKE_W = 5.0
FW_T = 2.0


def flywheel(D=100.0, t=FW_T, rim_w=FW_RIM_W, weight_holes=True):
    ro, ri = D / 2, D / 2 - rim_w
    body = cq.Workplane("XY").circle(ro).circle(ri).extrude(t)
    body = body.union(cq.Workplane("XY").circle(FW_HUB_R).extrude(t))
    for k in range(4):
        a = 45 + 90 * k
        body = body.union(cq.Workplane("XY").transformed(rotate=(0, 0, a))
                          .center((FW_HUB_R + ri) / 2, 0).rect(ri - FW_HUB_R + 2, FW_SPOKE_W).extrude(t))
    # 轮毂：中心 Ø9（让转子顶面中心凸台穿过去）+ 3 条 M2 径向长孔 r 5.6–7.2（三条互成 120°，自动定心）
    body = body.cut(cq.Workplane("XY").circle(4.5).extrude(t))
    for k in range(3):
        a = math.radians(90 + 120 * k)
        body = body.cut(slot(5.6 * math.cos(a), 5.6 * math.sin(a), 7.2 * math.cos(a), 7.2 * math.sin(a), 2.3).extrude(t))
    # 外圈 8 个 Ø4.4 配重孔：可选装 M4 螺栓 + 螺母加惯量（默认不装）
    if weight_holes:
        rm = (ro + ri) / 2
        for k in range(8):
            a = math.radians(22.5 * (2 * k + 1))
            body = body.cut(cq.Workplane("XY").center(rm * math.cos(a), rm * math.sin(a)).circle(2.2).extrude(t))
    return body


# ---------------------------------------------------------------------------
# 后立板：5052 铝 3 mm，装在 2040 后侧槽（Y = 10）上，中间垫 8 mm 隔离柱。
# 前面（朝摆）装摆角 AS5600，后面装 V4 板。坐标：X 沿桌沿，Y 向上（桌面 0）。
# ---------------------------------------------------------------------------
RP_T = 3.0
RP_X0, RP_X1 = -108.0, 28.0
RP_Y0, RP_Y1 = 1.0, 76.0
AXIS_Y = 35.0
V4_C = (-66.0, 45.0)


def rear_plate(t=RP_T):
    w, h = RP_X1 - RP_X0, RP_Y1 - RP_Y0
    body = cq.Workplane("XY").center((RP_X0 + RP_X1) / 2, (RP_Y0 + RP_Y1) / 2).rect(w, h).extrude(t)
    body = body.edges("|Z").fillet(4.0)
    cuts = []
    # 3 条 M5 横向长孔 → 2040 后侧槽（Y = 10），左右各 ±3 mm 调 AS5600 对中
    for x in (-92.0, -38.0, 16.0):
        cuts.append(slot(x - 3, 10, x + 3, 10, 5.5).extrude(t))
    # 摆角 AS5600：灯哥小板 16/19 孔位（和 2208 底座同一套），竖向 ±1.5 长孔吸收 KP08 中心高公差
    for (dx, dy) in ((8, 0), (-8, 0), (0, 9.5), (0, -9.5)):
        cuts.append(slot(dx, AXIS_Y + dy - 1.5, dx, AXIS_Y + dy + 1.5, 3.4).extrude(t))
    # 备用孔位：R15、45°（主方案轴承座后板用的那套），万一板子是这种孔位
    for a in (45, 135, 225, 315):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        cuts.append(slot(15 * c, AXIS_Y + 15 * s - 1.5, 15 * c, AXIS_Y + 15 * s + 1.5, 2.8).extrude(t))
    # V4 板 46 × 46，M2.5
    for sx in (-23, 23):
        for sy in (-23, 23):
            cuts.append(cq.Workplane("XY").center(V4_C[0] + sx, V4_C[1] + sy).circle(1.4).extrude(t))
    # 过线孔：摆角编码器线从前面绕到后面的 V4
    cuts.append(slot(-34, 60, -26, 60, 7.0).extrude(t))
    # 镂空减重（纯外观），不碰任何孔
    cuts.append(cq.Workplane("XY").center(*V4_C).circle(12.0).extrude(t))
    for c in cuts:
        body = body.cut(c)
    return body


# ---------------------------------------------------------------------------

def props(shape: cq.Workplane, rho: float, axis_pt=(0, 0, 0)):
    s = shape.val().wrapped
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(s, g)
    vol = g.Mass() * 1e-9  # mm³ → m³
    c = g.CentreOfMass()
    I = g.MomentOfInertia(gp_Ax1(gp_Pnt(*axis_pt), gp_Dir(0, 0, 1))) * 1e-15  # mm^5 → m^5
    return dict(mass=vol * rho, I_z=I * rho, com=(c.X(), c.Y(), c.Z()))


def main():
    (HERE / "DXF").mkdir(exist_ok=True)
    (HERE / "STEP").mkdir(exist_ok=True)
    out = {}
    parts = {
        "保底_摆臂_5052_t4": (arm(), RHO_AL, (0, 0, 0)),
        "保底_后立板_5052_t3": (rear_plate(), RHO_AL, (0, AXIS_Y, 0)),
    }
    for D in (100, 120):
        parts[f"保底_飞轮_D{D}_304_t2"] = (flywheel(D), RHO_304, (0, 0, 0))
    # 仿真对比用（不出图）：不开配重孔的同款
    extra = {f"飞轮_D{D}_t{t}_rim{w}": (flywheel(D, t, w, weight_holes=False), RHO_304, (0, 0, 0))
             for D in (100, 120) for t in (1.5, 2.0, 3.0) for w in (8.0, 10.0, 12.0)}
    for name, (shp, rho, ax) in parts.items():
        cq.exporters.export(shp.section(0.001), str(HERE / "DXF" / f"{name}.dxf"), exportType="DXF")
        cq.exporters.export(shp, str(HERE / "STEP" / f"{name}.step"))
        out[name] = props(shp, rho, ax)
    for name, (shp, rho, ax) in extra.items():
        out[name] = props(shp, rho, ax)
    for k, v in out.items():
        v["mass_g"] = round(v["mass"] * 1000, 2)
    (HERE / "mass_props.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    for k, v in out.items():
        print(f"{k:28s} {v['mass']*1000:7.1f} g  I_z {v['I_z']:.3e}  com {tuple(round(x,1) for x in v['com'])}")


if __name__ == "__main__":
    main()
