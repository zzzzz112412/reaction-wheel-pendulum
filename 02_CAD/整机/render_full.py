"""整机渲染（真实几何）。先跑 build_full.py 生成 _mesh/，再：
    xvfb-run -a python render_full.py
输出 预览/*.png。"""
import json
import math
import os
import sys

import vtk

HERE = os.path.dirname(os.path.abspath(__file__))
MESH = os.environ.get("RENDER_MESH", os.path.join(HERE, "_mesh"))   # 精简版：02_CAD/精简版/render_lean.py 改这两个
OUT = os.environ.get("RENDER_OUT", os.path.join(HERE, "预览"))
LEAN = bool(os.environ.get("RENDER_LEAN"))   # 精简版没有拖链和泄放盒
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "rail"))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "v3", "电子舱"))

PARTS = json.load(open(os.path.join(MESH, "_parts.json"), encoding="utf-8"))
MAT = {  # colour, specular, specular power, opacity
    "resin": ((0.055, 0.055, 0.062), 0.45, 60, 1.0),
    "brass": ((0.80, 0.60, 0.26), 0.9, 80, 1.0),
    "alu": ((0.13, 0.135, 0.145), 0.55, 30, 1.0),   # 黑色阳极氧化（BOM M5 / R1 都写的黑色）
    "steel": ((0.42, 0.44, 0.47), 0.7, 50, 1.0),
    "pcb": ((0.05, 0.22, 0.12), 0.3, 20, 1.0),
    "glass": ((0.30, 0.20, 0.10), 0.9, 100, 0.45),
    "belt": ((0.09, 0.09, 0.10), 0.1, 10, 1.0),
    "wood": ((0.20, 0.17, 0.15), 0.05, 5, 1.0),
}
MODE_RGB = {"A": (0.0, 0.67, 1.0), "B": (1.0, 0.43, 0.0), "C": (0.75, 0.0, 1.0)}


def reader(name):
    r = vtk.vtkSTLReader()
    r.SetFileName(os.path.join(MESH, name + ".stl"))
    n = vtk.vtkPolyDataNormals()
    n.SetInputConnection(r.GetOutputPort())
    n.SetFeatureAngle(30)
    n.SplittingOn()
    n.Update()
    return n


def actor_from(src, mat, xf=None):
    col, spec, sp, op = MAT[mat]
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(src.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    if xf is not None:
        a.SetUserTransform(xf)
    p = a.GetProperty()
    p.SetColor(*col)
    p.SetSpecular(spec)
    p.SetSpecularPower(sp)
    p.SetDiffuse(0.8)
    p.SetAmbient(0.12)
    p.SetOpacity(op)
    return a


def glow_sphere(center, r, rgb, opacity=1.0):
    s = vtk.vtkSphereSource()
    s.SetCenter(*center)
    s.SetRadius(r)
    s.SetThetaResolution(24)
    s.SetPhiResolution(24)
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(s.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    p = a.GetProperty()
    p.SetColor(*rgb)
    p.SetAmbient(1.0)
    p.SetDiffuse(0.0)
    p.SetSpecular(0.0)
    p.SetOpacity(opacity)
    p.LightingOff()
    return a


def belt_actor(x):
    import cadquery as cq
    import rail_v1 as R
    p = os.path.join(MESH, "_belt.stl")
    cq.exporters.export(R.belt(x), p, tolerance=0.1, angularTolerance=0.3)
    r = vtk.vtkSTLReader()
    r.SetFileName(p)
    r.Update()
    return actor_from(r, "belt")


def chain_actors(x):
    """拖链 10×15 R38（动段 + 回环 + 定段延伸），随小车位置变化。"""
    import cadquery as cq
    import rail_v1 as R
    out = []
    for k, (n, solid) in enumerate(R.chain_moving(x).items()):
        p = os.path.join(MESH, "_chain%d.stl" % k)
        cq.exporters.export(solid, p, tolerance=0.1, angularTolerance=0.3)
        r = vtk.vtkSTLReader()
        r.SetFileName(p)
        r.Update()
        out.append(actor_from(r, "belt"))
    return out


def p8b_actors():
    """P8B 泄放板接线盒（现货 ABS 盒 100×68×50 示意（X 326…394），放在桌面上、导轨 +X 端外面，不固定），
    一根 2 芯线经 PG7 接到驱动座。只画外形。"""
    out = []
    b = vtk.vtkCubeSource()
    b.SetBounds(326, 394, -82, -32, -182, -82)   # 68 宽沿 X，100 长朝 −Z
    n = vtk.vtkPolyDataNormals()
    n.SetInputConnection(b.GetOutputPort())
    out.append(actor_from(n, "steel"))
    out[-1].GetProperty().SetColor(0.50, 0.52, 0.55)
    g = vtk.vtkCylinderSource()   # PG7 格兰头
    g.SetRadius(6.5)
    g.SetHeight(14)
    g.SetResolution(32)
    t = vtk.vtkTransform()
    t.Translate(319, -60, -125)
    t.RotateZ(90)
    out.append(actor_from(g, "belt", t))
    ln = vtk.vtkLineSource()      # 2 芯线到驱动座 +X 面
    ln.SetPoint1(312, -60, -125)
    ln.SetPoint2(300, -60, -125)
    tube = vtk.vtkTubeFilter()
    tube.SetInputConnection(ln.GetOutputPort())
    tube.SetRadius(2.5)
    tube.SetNumberOfSides(16)
    out.append(actor_from(tube, "belt"))
    return out


def leds(ren, x, mode, tilt_deg):
    """5 颗状态灯（电子舱顶盖导光孔）+ 按钮灯环。平衡时灯条是“水平仪”，亮点跟着摆的倾斜走。"""
    import enclosure_v3 as E
    rgb = MODE_RGB[mode]
    p = 2.0 - max(-1.0, min(1.0, tilt_deg / 4.0)) * 2.0
    for i, lx in enumerate(sorted(E.LED_X, reverse=True)):  # LED 0 在 +X
        k = max(0.0, 1.0 - 0.8 * abs(i - p))
        if k <= 0.02:
            continue
        c = (lx + x, E.LID1 + 0.2, -E.LED_Y)  # 电子舱坐标 (X, Y, Z) -> 全局 (X, Z, -Y)
        ren.AddActor(glow_sphere(c, 1.6, rgb))
        ren.AddActor(glow_sphere(c, 3.2, rgb, 0.18 * k))
    bx, bz = E.BTN_XZ
    back = -(E.MAIN[3] + E.T) - 0.3
    for k in range(24):  # 按钮灯环
        a = 2 * math.pi * k / 24
        ren.AddActor(glow_sphere((bx + x + 6.6 * math.cos(a), bz + 6.6 * math.sin(a), back), 0.7, (0.3, 0.8, 1.0)))


def scene(name, cam, focal, x=30.0, deg=0.0, mode="A", w=1920, h=1200, view_angle=28, up=(0, 1, 0), bg="dark"):
    ren = vtk.vtkRenderer()
    if bg == "dark":
        ren.SetBackground(0.035, 0.04, 0.05)
        ren.SetBackground2(0.13, 0.15, 0.18)
    else:
        ren.SetBackground(0.95, 0.96, 0.97)
        ren.SetBackground2(0.80, 0.83, 0.87)
    ren.GradientBackgroundOn()
    ren.SetAutomaticLightCreation(False)
    tr = vtk.vtkTransform()
    tr.Translate(x, 0, 0)
    rt = vtk.vtkTransform()
    rt.Translate(x, 0, 0)
    rt.RotateZ(deg)
    for n, d in PARTS.items():
        if d["group"] == "tool":     # 扳手通道只用来查干涉，不画
            continue
        xf = rt if d["group"] == "rot" else (tr if d["group"] == "cart" else None)
        ren.AddActor(actor_from(reader(n), d["mat"], xf))
    ren.AddActor(belt_actor(x))
    for a in ([] if LEAN else chain_actors(x) + p8b_actors()):
        ren.AddActor(a)
    # 12-19 第 2 轮：第一版不装灯条（IO4 给了 +X 限位），渲染里也不画
    cam_ = ren.GetActiveCamera()
    cam_.SetPosition(*cam)
    cam_.SetFocalPoint(*focal)
    cam_.SetViewUp(*up)
    cam_.SetViewAngle(view_angle)
    ren.ResetCameraClippingRange()
    for pos, col, inten in (((500, 700, 900), (1.0, 0.97, 0.92), 0.95),     # key
                            ((-900, 300, 400), (0.55, 0.7, 1.0), 0.55),     # cool fill
                            ((-200, 600, -900), (0.6, 0.8, 1.0), 0.9),      # rim from behind
                            ((300, -200, 600), (1.0, 0.9, 0.8), 0.25)):     # under fill
        L = vtk.vtkLight()
        L.SetPosition(*pos)
        L.SetFocalPoint(*focal)
        L.SetColor(*col)
        L.SetIntensity(inten)
        ren.AddLight(L)
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.AddRenderer(ren)
    win.SetSize(w, h)
    win.SetMultiSamples(8)
    win.Render()
    f = vtk.vtkWindowToImageFilter()
    f.SetInput(win)
    f.Update()
    os.makedirs(OUT, exist_ok=True)
    wr = vtk.vtkPNGWriter()
    wr.SetFileName(os.path.join(OUT, name))
    wr.SetInputConnection(f.GetOutputPort())
    wr.Write()
    print(name)


if __name__ == "__main__":
    scene("整机_主视觉.png", (480, 330, 760), (-40, 20, -40), x=30, deg=0, mode="A")
    scene("整机_低角度_模式C.png", (-330, -40, 520), (-30, 40, -40), x=-60, deg=-6, mode="C", view_angle=34)
    scene("整机_操作面_后方.png", (-420, 360, -720), (-40, -30, -60), x=60, deg=0, mode="B")
    scene("整机_正视.png", (-40, 60, 1500), (-40, 0, -40), x=0, deg=0, mode="A", view_angle=26)
    scene("整机_飞轮特写.png", (150, 210, 260), (0, 120, 30), x=0, deg=0, mode="A", view_angle=30)
    scene("整机_泄放盒位置.png", (720, 380, -620), (240, -60, -110), x=-40, deg=0, mode="A", view_angle=30)
