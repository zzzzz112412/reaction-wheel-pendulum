"""保底版整机：装配 + 整圈干涉扫描 + 渲染。

    xvfb-run -a python build_fallback.py
输出：预览/保底_正面.png、预览/保底_后方.png、预览/保底_爆炸.png，干涉结果打印并写进 干涉检查.md。
外购件按公开尺寸画成简化外形（KP08 按 h15/a55/e42/b13/w29，2208 按 Ø28×16，F 夹按最坏情况：导杆离桌沿 20 mm）。
坐标同 fallback_parts.py：X 沿桌沿，Y 向上（桌面 0），Z 朝桌外（2040 前面 0，桌沿 −10），摆轴 X 0 / Y 35。
"""
from __future__ import annotations

import math
import os
from pathlib import Path

import cadquery as cq
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

import fallback_parts as fp

HERE = Path(__file__).parent
AY = fp.AXIS_Y
# 摆的 Z 方向叠层（摆轴端法兰面 = 臂背面）
Z_ARM = 14.0
Z_ARM1 = Z_ARM + fp.ARM_T
Z_BOARD = Z_ARM1 + 3.0            # 3 mm 尼龙垫柱
Z_MOTOR = Z_BOARD + 1.6 + 1.5     # 板 + 调隙垫片
MOTOR_H = 16.0
Z_FW = Z_MOTOR + MOTOR_H


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def cyl_z(r, z0, z1, x=0.0, y=AY):
    return cq.Workplane("XY").circle(r).extrude(z1 - z0).translate((x, y, z0))


def static_parts():
    P = {}
    P["桌面"] = (box(-420, 420, -118, 0, -500, -10), "wood")
    prof = box(-250, 250, 0, 20, -40, 0)
    for zc in (-10, -30):  # 顶面两条槽
        prof = prof.cut(box(-250, 250, 14, 20, zc - 3, zc + 3))
    for yc in (10,):       # 前后侧槽
        prof = prof.cut(box(-250, 250, yc - 3, yc + 3, -6, 0)).cut(box(-250, 250, yc - 3, yc + 3, -40, -34))
    P["2040×500"] = (prof, "alu")
    for zc, nm in ((-10, "KP08 前"), (-30, "KP08 后")):
        base = box(-27.5, 27.5, 20, 25, zc - 6.5, zc + 6.5)
        body = cq.Workplane("XY").circle(14).extrude(13).translate((0, AY, zc - 6.5))
        body = body.union(box(-14, 14, 20, AY, zc - 6.5, zc + 6.5)).cut(cyl_z(4.0, zc - 7, zc + 7))
        P[nm] = (base.union(body), "zinc")
    # 后立板（Z −51…−48）+ 3 个 8 mm 隔离柱 + 摆角 AS5600 + V4
    P["后立板"] = (fp.rear_plate().translate((0, 0, -51)), "alu")
    sp = None
    for x in (-92.0, -38.0, 16.0):
        s_ = cq.Workplane("XY").circle(5).circle(2.6).extrude(8).translate((x, 10, -48))
        sp = s_ if sp is None else sp.union(s_)
    P["M5 隔离柱"] = (sp, "steel")
    P["摆角 AS5600"] = (cq.Workplane("XY").circle(17.5).extrude(1.6).translate((0, AY, -45)), "pcb")
    P["V4 板"] = (box(-91, -41, 20, 70, -62.6, -61).union(box(-85, -47, 26, 64, -74, -62.6)), "pcb")
    # F 夹（最坏：导杆 20×8 离桌沿 20 mm 外，即 Z 0…+20 都算导杆可能在的位置）
    for x in (-220, 220):
        cl = box(x - 10, x + 10, -150, 45, 0, 20)
        cl = cl.union(box(x - 12, x + 12, 20, 32, -70, 20))      # 上钳口压在型材上
        cl = cl.union(box(x - 12, x + 12, -130, -118, -70, 20))  # 下钳口
        P[f"F 夹 X{x:+d}"] = (cl, "clamp")
    return P


def rotating_parts():
    """摆在“下垂”(φ = 0) 时的几何，绕 (0, AY) 转 φ 得到其它角度。"""
    R = {}
    R["轴 Ø8×55"] = (cyl_z(4, -38.5, 16.5), "steel")
    R["磁铁"] = (cyl_z(3, -41, -38.5), "magnet")
    R["法兰联轴器"] = (cyl_z(7, 0, 10).union(cyl_z(11, 10, Z_ARM)), "steel")
    arm = fp.arm().rotate((0, 0, 0), (0, 0, 1), -90).translate((0, AY, Z_ARM))   # 臂朝 −Y（下垂）
    R["摆臂"] = (arm, "alu")
    mc = (0, AY - fp.ARM_L)
    R["电机端 AS5600"] = (cq.Workplane("XY").circle(17.5).extrude(1.6).translate((mc[0], mc[1], Z_BOARD)), "pcb")
    R["2208 电机"] = (cq.Workplane("XY").circle(14).extrude(MOTOR_H).translate((mc[0], mc[1], Z_MOTOR)), "motor")
    R["飞轮 Ø120"] = (fp.flywheel(120).translate((mc[0], mc[1], Z_FW)), "steel_fw")
    return R


def rot(shape: cq.Workplane, phi_deg: float):
    return shape.rotate((0, AY, 0), (0, AY, 1), phi_deg)


def dist(a: cq.Workplane, b: cq.Workplane) -> float:
    d = BRepExtrema_DistShapeShape(a.val().wrapped, b.val().wrapped)
    d.Perform()
    return d.Value()


def sweep(S, R):
    swing = {k: v for k, v in R.items() if k in ("摆臂", "电机端 AS5600", "2208 电机", "飞轮 Ø120")}
    worst = {}
    for phi in range(0, 360, 10):
        for rn, (rs, _) in swing.items():
            r_ = rot(rs, phi)
            for sn, (ss, _) in S.items():
                d = dist(r_, ss)
                if sn not in worst or d < worst[sn][0]:
                    worst[sn] = (d, phi, rn)
    # 轴端静态件：法兰 ↔ 前 KP08，磁铁 ↔ 摆角 AS5600、磁铁 ↔ 后 KP08
    pairs = [("法兰联轴器", "KP08 前"), ("磁铁", "摆角 AS5600"), ("磁铁", "KP08 后"), ("摆臂", "KP08 前"), ("摆臂", "2040×500")]
    fixed = [(a, b, dist(R[a][0], S[b][0])) for a, b in pairs]
    return worst, fixed


COL = {"wood": (0.22, 0.18, 0.15), "alu": (0.12, 0.125, 0.135), "zinc": (0.55, 0.56, 0.58), "steel": (0.62, 0.64, 0.67),
       "steel_fw": (0.72, 0.74, 0.77), "pcb": (0.05, 0.22, 0.12), "clamp": (0.65, 0.12, 0.10), "motor": (0.08, 0.08, 0.09),
       "magnet": (0.5, 0.5, 0.55)}


def render(S, R, phi, name, cam, focal, explode=False):
    import vtk
    ren = vtk.vtkRenderer()
    ren.SetBackground(0.93, 0.94, 0.95)
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.AddRenderer(ren)
    win.SetSize(1600, 1100)
    tmp = HERE / "_mesh"
    tmp.mkdir(exist_ok=True)
    items = list(S.items()) + [(k, (rot(v[0], phi), v[1])) for k, v in R.items()]
    for i, (nm, (shp, mat)) in enumerate(items):
        if explode:
            dz = {"法兰联轴器": 25, "摆臂": 45, "电机端 AS5600": 70, "2208 电机": 95, "飞轮 Ø120": 125,
                  "后立板": -40, "摆角 AS5600": -20, "V4 板": -70, "M5 隔离柱": -20, "轴 Ø8×55": 10, "磁铁": -10}.get(nm, 0)
            if nm.startswith("F 夹"):
                continue
            shp = shp.translate((0, 0, dz))
        f = tmp / f"{i}.stl"
        cq.exporters.export(shp, str(f), tolerance=0.05, angularTolerance=0.1)
        r = vtk.vtkSTLReader(); r.SetFileName(str(f))
        n = vtk.vtkPolyDataNormals(); n.SetInputConnection(r.GetOutputPort()); n.SetFeatureAngle(30); n.SplittingOn()
        m = vtk.vtkPolyDataMapper(); m.SetInputConnection(n.GetOutputPort())
        a = vtk.vtkActor(); a.SetMapper(m)
        p = a.GetProperty(); p.SetColor(*COL[mat]); p.SetSpecular(0.5); p.SetSpecularPower(40); p.SetDiffuse(0.8); p.SetAmbient(0.15)
        ren.AddActor(a)
    c = ren.GetActiveCamera()
    c.SetPosition(*cam); c.SetFocalPoint(*focal); c.SetViewUp(0, 1, 0); c.SetViewAngle(30)
    ren.ResetCameraClippingRange()
    lk = vtk.vtkLightKit(); lk.AddLightsToRenderer(ren)
    win.Render()
    w2i = vtk.vtkWindowToImageFilter(); w2i.SetInput(win); w2i.Update()
    wr = vtk.vtkPNGWriter(); (HERE / "预览").mkdir(exist_ok=True)
    wr.SetFileName(str(HERE / "预览" / f"{name}.png")); wr.SetInputConnection(w2i.GetOutputPort()); wr.Write()


def main():
    S, R = static_parts(), rotating_parts()
    worst, fixed = sweep(S, R)
    lines = ["# 保底版干涉检查（build_fallback.py 自动生成）", "",
             "摆臂 + 电机端 AS5600 + 电机 + Ø120 飞轮绕摆轴整圈（每 10°）扫一遍，和每个静止件的最小距离。"
             "F 夹按最坏情况（导杆在桌沿外 0–20 mm 的整个范围）。", "",
             "| 静止件 | 最小距离 | 出现在 | 哪个转动件 |", "|---|---|---|---|"]
    for sn, (d, phi, rn) in sorted(worst.items(), key=lambda kv: kv[1][0]):
        lines.append(f"| {sn} | {d:.1f} mm | φ = {phi}°（0 = 下垂） | {rn} |")
    lines += ["", "| 固定配对 | 距离 |", "|---|---|"]
    for a, b, d in fixed:
        lines.append(f"| {a} ↔ {b} | {d:.1f} mm |")
    txt = "\n".join(lines) + "\n"
    (HERE / "干涉检查.md").write_text(txt, encoding="utf-8")
    print(txt)
    render(S, R, 150, "保底_正面", cam=(420, 260, 620), focal=(0, 20, -20))
    render(S, R, 200, "保底_后方", cam=(-380, 260, -520), focal=(-30, 20, -30))
    render(S, R, 0, "保底_爆炸", cam=(520, 160, 420), focal=(0, -10, 0), explode=True)


if __name__ == "__main__":
    main()
