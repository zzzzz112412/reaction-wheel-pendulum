"""三种飞轮并排对比图（同一比例，外端面朝观众）：Ø120 / Ø100 / Ø85（默认）。
    xvfb-run -a python render_flywheels.py → 预览/飞轮_Ø120_Ø100_Ø85.png"""
import os
import vtk
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
STL = os.path.join(os.path.dirname(HERE), "v4", "STL")
OUT = os.path.join(HERE, "预览", "飞轮_Ø120_Ø100_Ø85.png")
SETS = [("Ø120（原来）", "飞轮_v4", "飞轮_v4_金属环_参考", -135),
        ("Ø100（保险）", "飞轮_v4_D100", "飞轮_v4_金属环_参考_D100", 0),
        ("Ø85（默认）", "飞轮_v4_D85", "飞轮_v4_金属环_参考_D85", 122)]
W, H = 2000, 1000


def actor(name, rgb, spec, x):
    r = vtk.vtkSTLReader(); r.SetFileName(os.path.join(STL, name + ".STL"))
    n = vtk.vtkPolyDataNormals(); n.SetInputConnection(r.GetOutputPort()); n.SetFeatureAngle(30); n.SplittingOn()
    m = vtk.vtkPolyDataMapper(); m.SetInputConnection(n.GetOutputPort())
    a = vtk.vtkActor(); a.SetMapper(m); a.SetPosition(x, 0, 0)
    p = a.GetProperty(); p.SetColor(*rgb); p.SetSpecular(spec); p.SetSpecularPower(70); p.SetDiffuse(0.8)
    return a


def main():
    ren = vtk.vtkRenderer(); ren.SetBackground(0.93, 0.93, 0.94)
    for _, body, ring, x in SETS:
        ren.AddActor(actor(body, (0.06, 0.06, 0.07), 0.45, x))
        ren.AddActor(actor(ring, (0.80, 0.60, 0.26), 0.9, x))
    for pos, inten in (((300, 400, 900), 0.9), ((-500, -200, 600), 0.45)):
        l = vtk.vtkLight(); l.SetPosition(*pos); l.SetFocalPoint(0, 0, 0); l.SetIntensity(inten); ren.AddLight(l)
    cam = ren.GetActiveCamera()
    cam.SetFocalPoint(-6, -10, 0); cam.SetPosition(-6, -50, 560); cam.SetViewUp(0, 1, 0); cam.SetViewAngle(24)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(W, H)
    win.SetMultiSamples(8); win.Render()
    g = vtk.vtkWindowToImageFilter(); g.SetInput(win); g.Update()
    w = vtk.vtkPNGWriter(); w.SetFileName(OUT); w.SetInputConnection(g.GetOutputPort()); w.Write()
    im = Image.open(OUT).convert("RGB"); d = ImageDraw.Draw(im)
    font = None
    for f in ("/usr/share/fonts/opentype/unifont/unifont_jp.otf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
        if os.path.exists(f):
            font = ImageFont.truetype(f, 46); break
    # 文字位置：把三个飞轮中心投影到屏幕
    coord = vtk.vtkCoordinate(); coord.SetCoordinateSystemToWorld()
    for label, _, _, x in SETS:
        coord.SetValue(x, -66, 0)
        u, v = coord.GetComputedDisplayValue(ren)
        tw = d.textlength(label, font=font)
        d.text((u - tw / 2, H - v), label, fill=(30, 30, 30), font=font)
    im.save(OUT)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
