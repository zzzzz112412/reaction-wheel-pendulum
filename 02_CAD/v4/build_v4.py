"""导出 V4 的全部打印件（STL + STEP）、金属环 DXF，以及渲染/干涉检查用的总装网格。
运行：python build_v4.py            （需要 cadquery；约 1–2 分钟）
输出：STL/、STEP/、DXF/、_assembly/（总装网格，给渲染和扫描用，不打印）"""
import math
import os
import sys
import json
import cadquery as cq
from common import *
import v3_port as V3
import flywheel_v4 as FW
import parts_v4 as PV

HERE = os.path.dirname(os.path.abspath(__file__))
STL_TOL, STL_ANG = 0.01, math.radians(2)      # 和 v3 的精细导出一致：0.01 mm / 2°


def out(*p):
    path = os.path.join(HERE, *p)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    return path


def export(shape, name, step=True):
    cq.exporters.export(shape, out("STL", name + ".STL"), tolerance=STL_TOL, angularTolerance=STL_ANG)
    if step:
        cq.exporters.export(shape, out("STEP", name + ".STEP"))
    v = shape.val().Volume() / 1000
    print(f"{name:28s} {v:7.2f} cm³  {v*1.2:6.1f} g (树脂 1.2)")
    return v


def asm_mesh(shape, name, tol=0.05):
    cq.exporters.export(shape, out("_assembly", name + ".stl"), tolerance=tol, angularTolerance=0.2)


def hardware():
    """外购件的近似外形（只用于渲染和干涉检查）。"""
    hw = {}
    hw["shaft"] = rev_z([(0, -52), (4, -52), (4, 13), (0, 13)])
    hw["bearing_out"] = _rings([(-3), (-33)], 5.5, 8, 5)
    hw["bearing_in"] = _rings([(-3), (-33)], 4, 5.3, 5)
    hw["collar"] = rev_z([(4, -46), (9, -46), (9, -37), (4, -37)])
    hw["motor_base"] = circ_xy(0, L_ARM, 13.5, 8, 12)
    hw["motor_bell"] = circ_xy(0, L_ARM, 14, 12, Z_ROTOR_TOP).cut(circ_xy(0, L_ARM, 4, 30, 35))
    # 电机端 AS5600：按 v3 包络（Ø35 板 + 背面插头 6.5 × 13 × 5），板背面在 Z = −0.6
    pcb = circ_xy(0, L_ARM, 17.5, -0.6, 1.0).union(box(14, 20.5, L_ARM - 6.5, L_ARM + 6.5, -5.6, -0.6))
    hw["as5600_motor"] = pcb
    hw["as5600_pivot"] = circ_xy(0, 0, 17.5, -60.1, -58.5)
    hw["v4_board"] = box(-105, -55, YP + 8, YP + 9.6, -80, -30)
    hw["v4_parts"] = box(-100, -62, YP + 9.6, YP + 14, -75, -38)
    hw["profile"] = V3.profile2020(SEG_X0, SEG_X1)
    # 小车版的导轨部分（按 Rail_Interface v1；外购件包络）
    hw["base2040"] = box(-395, 305, -82, -62, -72, -32)
    hw["rail"] = box(-295, 205, -62, -54, -48, -36)
    hw["carriage"] = box(-45 - 22.7, -45 + 22.7, -54, -49, -55.5, -28.5)
    hw["adapter"] = box(-84, -6, -49, -43, -56, -28).union(box(-30, -6, -52, -45, -112, -56))
    hw["stepper"] = box(215, 257, -50, -10, -107.4, -65.4)
    hw["driver_box"] = box(210, 300, -82, -47, -150, -65)
    hw["idler"] = box(-340, -300, -82, -50, -110, -74)
    hw["limit_sw"] = box(150, 170, -62, -48, -70, -58).union(box(-206, -186, -62, -48, -70, -58))
    hw["table"] = box(-500, 400, -112, -82, -400, PZF)
    hw["clamp_r"] = V3.clamp_env(CLAMP_X[1]).translate((0, DY_BASE, 0))
    hw["clamp_l"] = V3.clamp_env(CLAMP_X[0]).translate((0, DY_BASE, 0))
    # 飞轮压环螺栓，ISO 7380 圆头：M4 头 Ø7.6 × 2.2（Ø120 / Ø100），M3 头 Ø5.7 × 1.65（Ø85）
    b = None
    m3 = FW.P["BOLT_D_CLR"] < 4.0
    hr, hh, s_ = (2.85, 1.65, 2.0) if m3 else (3.8, 2.2, 2.5)
    for k in range(6):
        a = math.radians(60 * k)
        x, y = FW.P["BOLT_R"] * math.cos(a), FW.P["BOLT_R"] * math.sin(a)
        h = cq.Workplane("XY", origin=(x, y + L_ARM, Z_ROTOR_TOP + FW.HUB_BOSS + FW.P["F"])).sphere(hr)
        h = h.intersect(box(x - 4, x + 4, y + L_ARM - 4, y + L_ARM + 4, Z_ROTOR_TOP + FW.HUB_BOSS + FW.P["F"], Z_ROTOR_TOP + FW.HUB_BOSS + FW.P["F"] + hh))
        h = h.cut(cq.Workplane("XY", origin=(x, y + L_ARM, Z_ROTOR_TOP + FW.HUB_BOSS + FW.P["F"] + 0.6)).polygon(6, s_ / math.cos(math.pi / 6)).extrude(3))
        b = h if b is None else b.union(h)
    hw["fw_bolts"] = b
    return hw


def _rings(zs, ri, ro, w):
    r = None
    for z in zs:
        s = rev_z([(ri, z - w / 2), (ro, z - w / 2), (ro, z + w / 2), (ri, z + w / 2)])
        r = s if r is None else r.union(s)
    return r


def main(quick=False):
    vols = {}
    fw_place = lambda s: s.translate((0, L_ARM, Z_ROTOR_TOP + FW.HUB_BOSS))
    fb, fm = FW.body(), FW.metal_ring()
    vols["飞轮_v4"] = export(fb, "飞轮_v4")
    export(fm, "飞轮_v4_金属环_参考", step=True)
    FW.write_ring_dxf(FW.P, out("DXF", "飞轮_v4_金属环_激光切割.dxf"))
    for tag, p in (("D100", FW.P100), ("D85", FW.P85)):     # 小号飞轮（同一个轮毂接口）
        vols[f"飞轮_v4_{tag}"] = export(FW.body(p), f"飞轮_v4_{tag}")
        export(FW.metal_ring(p), f"飞轮_v4_金属环_参考_{tag}", step=True)
        FW.write_ring_dxf(p, out("DXF", f"飞轮_v4_{tag}_金属环_激光切割.dxf"))
    arm, cover = PV.arm_v4(), PV.arm_cover()
    vols["摆臂_v4"] = export(arm, "摆臂_v4")
    vols["摆臂_v4_走线槽盖"] = export(cover, "摆臂_v4_走线槽盖")
    seats = {}
    # 16.05 / 16.20 = 树脂（SLA）；16.30 = 普通 FDM（孔会缩 0.1–0.2 mm），三道刻线区分
    for d, m in ((16.05, 1), (16.20, 2), (16.30, 3)):
        s, info = PV.seat_v4(d, m)
        print("  三角纹（通过壁厚检查 / 总数）:", info)
        seats[d] = s
        vols[f"轴承座_v4_D{d:.2f}"] = export(s, f"轴承座_v4_D{d:.2f}")
    # 12-19 第 2 轮：FDM 默认 = 压筋版（孔 Ø16.6 + 6 条筋，过盈 0.2，不用挑档、不靠胶填缝）
    s, info = PV.seat_v4(16.6, 0, ribs=True)
    vols["轴承座_v4_压筋"] = export(s, "轴承座_v4_压筋")
    cap_r, cap_l = PV.end_cap(+1, SEG_X1), PV.end_cap(-1, SEG_X0)
    vols["型材端盖_v4"] = export(cap_r, "型材端盖_v4")
    hood = PV.clamp_hood(CLAMP_X[1])
    vols["G字夹罩_v4"] = export(hood, "G字夹罩_v4")
    hood_l = PV.clamp_hood(CLAMP_X[0])
    tray = V3.v4tray_v3()          # V4 托板不改，继续打 v3/STL/V4托板_v3.STL
    json.dump(vols, open(out("STL", "_volumes.json"), "w"), ensure_ascii=False, indent=1)

    # ---- 总装网格（装配坐标）
    A = {
        "fw_body": fw_place(fb), "fw_ring": fw_place(fm),
        "arm": arm, "arm_cover": cover, "seat": seats[16.05], "cap_r": cap_r, "cap_l": cap_l,
        "hood_r": hood, "hood_l": hood_l, "tray": tray,
    }
    A.update(hardware())
    for k, s in A.items():
        asm_mesh(s, k)
    print("assembly meshes:", len(A))


if __name__ == "__main__":
    main()
