"""总装预览图。需要 VTK 和 X：  xvfb-run -a python render_rail.py"""
import os, tempfile
import cadquery as cq
import vtk
import rail_v1 as R

HERE = os.path.dirname(os.path.abspath(__file__))
TMP = tempfile.mkdtemp()
BLACK, ALU, STEEL, BELT, WOOD, GHOST = (0.09, 0.09, 0.10), (0.72, 0.74, 0.77), (0.55, 0.57, 0.6), (0.15, 0.15, 0.16), (0.55, 0.42, 0.30), (0.2, 0.22, 0.25)


def actor(shape, color, opacity=1.0):
    p = os.path.join(TMP, "s%d.stl" % id(shape))
    cq.exporters.export(shape, p, tolerance=0.05, angularTolerance=0.15)
    r = vtk.vtkSTLReader(); r.SetFileName(p); r.Update()
    n = vtk.vtkPolyDataNormals(); n.SetInputConnection(r.GetOutputPort()); n.SetFeatureAngle(35); n.Update()
    m = vtk.vtkPolyDataMapper(); m.SetInputConnection(n.GetOutputPort())
    a = vtk.vtkActor(); a.SetMapper(m)
    pr = a.GetProperty(); pr.SetColor(*color); pr.SetOpacity(opacity)
    pr.SetSpecular(0.35); pr.SetSpecularPower(40); pr.SetDiffuse(0.85); pr.SetAmbient(0.18)
    return a


def pendulum(x):
    arm = R.box((-8, 8), (0, 120), (0, 8)).union(R.cyl_z(0, 0, 0, 14, 22))
    wheel = R.cyl_z(0, 120, 10, 22, 120).cut(R.cyl_z(0, 120, 9, 23, 100)).union(R.cyl_z(0, 120, 8, 12, 104))
    motor = R.cyl_z(0, 120, 8, 34, 28)
    return [(arm.translate((x, 0, 0)), BLACK), (wheel.translate((x, 0, 0)), BLACK), (motor.translate((x, 0, 0)), STEEL)]


def scene(x, cam_pos, focal, name, w=1600, h=1000):
    ren = vtk.vtkRenderer(); ren.SetBackground(0.94, 0.95, 0.96); ren.SetBackground2(0.80, 0.83, 0.87); ren.GradientBackgroundOn()
    ren.AddActor(actor(R.box((-450, 360), (R.TABLE_Y - 18, R.TABLE_Y), (-200, -32)), WOOD))
    for k, v in R.env_static().items():
        if k.startswith("G字夹") or k == "拖链固定段":
            ren.AddActor(actor(v, GHOST, 0.5)); continue
        ren.AddActor(actor(v, ALU if k in ("2040",) else STEEL if k != "42步进" else BLACK))
    for k, v in R.env_moving(x).items():
        if k == "2020小车段":
            ren.AddActor(actor(v, ALU))
        elif k == "MGN12H":
            ren.AddActor(actor(v, STEEL))
        else:
            ren.AddActor(actor(v, GHOST, 0.35))
    ren.AddActor(actor(R.belt(x), BELT))
    for n, fn in R.PRINTED.items():
        if n == "小车锁块":
            continue
        s = fn()
        if n == "小车转接板":
            s = s.translate((x, 0, 0))
        ren.AddActor(actor(s, BLACK))
    for s, c in pendulum(x):
        ren.AddActor(actor(s, c))
    cam = ren.GetActiveCamera(); cam.SetPosition(*cam_pos); cam.SetFocalPoint(*focal); cam.SetViewUp(0, 1, 0)
    ren.ResetCameraClippingRange()
    l = vtk.vtkLight(); l.SetPosition(300, 600, 600); l.SetFocalPoint(0, 0, 0); ren.AddLight(l)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(w, h); win.SetMultiSamples(8); win.Render()
    f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.Update()
    wr = vtk.vtkPNGWriter(); os.makedirs(os.path.join(HERE, "预览"), exist_ok=True)
    wr.SetFileName(os.path.join(HERE, "预览", name)); wr.SetInputConnection(f.GetOutputPort()); wr.Write()
    print(name)


if __name__ == "__main__":
    scene(0, (520, 420, 900), (-40, -30, -60), "导轨_总装_正面.png")
    scene(120, (-650, 500, -700), (-20, -50, -80), "导轨_总装_后面.png")
    scene(0, (700, 160, -520), (200, -60, -100), "导轨_驱动端.png")
