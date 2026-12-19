"""装配爆炸图：5 个步骤，每步把这一步要装的零件沿各自方向拉开，已经装好的零件画成半透明灰色当背景。
零件上标编号，编号对应 01_Docs/Assembly_Exploded.md 里的表。先跑 build_full.py 生成 _mesh/，再：
    xvfb-run -a python render_exploded.py      → 预览/爆炸_步骤N.png"""
import os
import vtk
import render_full as RF

# 每一步：(标题, [(零件, 拉开方向 mm)])。方向是装配时零件"从哪里来"的反方向。
STEPS = [
    ("1 导轨底座", [("桌面", (0, 0, 0)), ("F夹垫块-X", (0, 70, 0)), ("F夹垫块+X", (0, 70, 0)), ("2040导轨座", (0, 35, 0)),
                ("MGN12导轨", (0, 110, 0)), ("缓冲座-X", (0, 160, 0)), ("缓冲座+X", (0, 160, 0)),
                ("刻度尺-X", (0, 0, 90)), ("刻度尺+X", (0, 0, 90)), ("F夹-X", (0, 230, 60)), ("F夹+X", (0, 230, 60))]),
    ("2 驱动端和惰轮", [("驱动座", (0, 0, -60)), ("42步进", (0, 120, -60)), ("带轮", (0, -60, -60)), ("驱动座盖", (0, 50, -150)),
                   ("电机罩", (0, 220, -60)), ("惰轮座", (0, 0, -80)), ("惰轮", (0, 90, -80))]),
    ("3 小车", [("MGN12H滑块", (0, 0, 0)), ("滑块转接板", (0, 40, 0)), ("2020小车段", (0, 100, 0)), ("型材端盖-X", (-60, 100, 0)),
              ("型材端盖+X", (60, 100, 0)), ("轴承座", (0, 170, 60)), ("轴承", (0, 170, 140)), ("摆角AS5600", (0, 170, -60))]),
    ("4 电子舱", [("电子舱底壳", (0, 60, 0)), ("V4主板", (0, 120, 0)), ("电子舱顶盖", (0, 190, 0)), ("电子舱视窗", (0, 250, 0))]),
    ("5 摆", [("转轴", (0, 0, -60)), ("轴环", (0, 0, -120)), ("摆臂", (0, 0, 50)), ("走线槽盖", (0, 0, 110)),
             ("电机端AS5600", (0, 0, 80)), ("电机底座", (0, 0, 140)), ("电机转子", (0, 0, 190)), ("飞轮", (0, 0, 250)),
             ("黄铜环", (0, 0, 310)), ("飞轮螺栓", (0, 0, 360))]),
]
CAMS = [((520, 520, 760), (-40, -40, -60)), ((650, 520, -560), (0, -40, -110)), ((420, 360, 520), (-50, 20, -40)),
        ((400, 380, 420), (-60, 0, -50)), ((360, 260, 560), (-10, 60, 60))]


def bounds_center(name, off):
    r = RF.reader(name).GetOutput()
    b = r.GetBounds()
    return ((b[0] + b[1]) / 2 + off[0], max(b[3], b[2]) + off[1] + 6, (b[4] + b[5]) / 2 + off[2])


def label(ren, pos, txt):
    t = vtk.vtkBillboardTextActor3D()
    t.SetInput(txt)
    t.SetPosition(*pos)
    p = t.GetTextProperty()
    p.SetFontSize(30)
    p.SetBold(True)
    p.SetColor(0.9, 0.35, 0.0)
    p.SetBackgroundColor(1, 1, 1)
    p.SetBackgroundOpacity(0.85)
    p.SetJustificationToCentered()
    ren.AddActor(t)


def render(i):
    title, items = STEPS[i]
    ren = vtk.vtkRenderer()
    ren.SetBackground(0.97, 0.97, 0.98)
    ren.SetBackground2(0.84, 0.86, 0.89)
    ren.GradientBackgroundOn()
    done = set()
    for k in range(i):
        done |= {n for n, _ in STEPS[k][1]}
    now = {n for n, _ in items}
    for n in done - now:
        if n == "桌面" and i >= 1:
            continue
        a = RF.actor_from(RF.reader(n), RF.PARTS[n]["mat"])
        a.GetProperty().SetColor(0.72, 0.74, 0.77)
        a.GetProperty().SetOpacity(0.22)
        ren.AddActor(a)
    num = 0
    bb = [1e9, -1e9, 1e9, -1e9, 1e9, -1e9]
    for n, off in items:
        tr = vtk.vtkTransform()
        tr.Translate(*off)
        mat = RF.PARTS[n]["mat"]
        a = RF.actor_from(RF.reader(n), "alu" if mat == "wood" else mat, tr)
        if n == "桌面":
            a.GetProperty().SetColor(0.55, 0.45, 0.36)
            a.GetProperty().SetOpacity(0.5)
            continue_label = False
        else:
            continue_label = True
        ren.AddActor(a)
        if continue_label:
            a.GetMapper().Update()
            b = a.GetBounds()
            for q in range(3):
                bb[2 * q] = min(bb[2 * q], b[2 * q]); bb[2 * q + 1] = max(bb[2 * q + 1], b[2 * q + 1])
            num += 1
            label(ren, bounds_center(n, off), str(num))
    cam = ren.GetActiveCamera()
    cam.SetPosition(*CAMS[i][0])
    cam.SetFocalPoint(*CAMS[i][1])
    cam.SetViewUp(0, 1, 0)
    cam.SetViewAngle(30)
    ren.ResetCamera(bb)
    cam.Zoom((1.15, 0.95, 1.4, 1.3, 1.8)[i])
    ren.ResetCameraClippingRange()
    ren.SetAutomaticLightCreation(True)
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.AddRenderer(ren)
    win.SetSize(1600, 1100)
    win.SetMultiSamples(8)
    win.Render()
    f = vtk.vtkWindowToImageFilter()
    f.SetInput(win)
    f.Update()
    wr = vtk.vtkPNGWriter()
    out = os.path.join(RF.OUT, f"爆炸_步骤{i + 1}.png")
    wr.SetFileName(out)
    wr.SetInputConnection(f.GetOutputPort())
    wr.Write()
    print(out, [n for n, _ in items if n != "桌面"])


if __name__ == "__main__":
    for i in range(len(STEPS)):
        render(i)
