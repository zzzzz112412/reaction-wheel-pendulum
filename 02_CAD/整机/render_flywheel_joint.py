"""飞轮 ↔ 2208 转子 连接示意（Ø85 默认飞轮）：左 = 爆炸图，右 = 剖面（切过一颗螺丝）。
    cd 02_CAD/整机 && xvfb-run -a python render_flywheel_joint.py → 预览/飞轮_电机连接.png
转子按商家安装图画的近似外形（Ø28，顶面中间约 Ø8 凸台，3 × M2 在 r = 6.2），只用来示意。"""
import math
import os
import sys
import tempfile

import cadquery as cq
import vtk
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "v4"))
import flywheel_v4 as FW  # noqa: E402

OUT = os.path.join(HERE, "预览", "飞轮_电机连接.png")
TMP = tempfile.mkdtemp()
R_BOLT = 6.2


def cyl(r, z0, z1, x=0, y=0):
    return cq.Workplane("XY", origin=(x, y, z0)).circle(r).extrude(z1 - z0)


def rotor():
    r = cyl(14, -14, 0).union(cyl(3.9, 0, 1.5))
    r = r.cut(cyl(13.2, -15, -2))          # 外转子是个“碗”
    for k in range(3):
        a = math.radians(120 * k)
        r = r.cut(cyl(1.0, -3, 0.1, R_BOLT * math.cos(a), R_BOLT * math.sin(a)))
    stator = cyl(12.6, -14, -2.6).cut(cyl(4, -15, 0))
    return r, stator


def screws(z0):
    """3 × M2×6 内六角（头 Ø3.8 × 2），头底面在 z0。"""
    out = None
    for k in range(3):
        a = math.radians(120 * k)
        x, y = R_BOLT * math.cos(a), R_BOLT * math.sin(a)
        head = cyl(1.9, z0, z0 + 2.0, x, y).cut(
            cq.Workplane("XY", origin=(x, y, z0 + 1.0)).polygon(6, 1.5 / math.cos(math.pi / 6)).extrude(2))
        s = head.union(cyl(1.0, z0 - 6, z0, x, y))
        out = s if out is None else out.union(s)
    return out


def stl(shape, name):
    p = os.path.join(TMP, name + ".stl")
    cq.exporters.export(shape, p, tolerance=0.02, angularTolerance=0.1)
    return p


def actor(path, rgb, spec=0.4, pos=(0, 0, 0)):
    r = vtk.vtkSTLReader(); r.SetFileName(path)
    n = vtk.vtkPolyDataNormals(); n.SetInputConnection(r.GetOutputPort()); n.SetFeatureAngle(35); n.SplittingOn()
    m = vtk.vtkPolyDataMapper(); m.SetInputConnection(n.GetOutputPort())
    a = vtk.vtkActor(); a.SetMapper(m); a.SetPosition(*pos)
    pr = a.GetProperty(); pr.SetColor(*rgb); pr.SetSpecular(spec); pr.SetSpecularPower(50)
    return a


def render(actors, cam_pos, focal, w, h, angle=30):
    ren = vtk.vtkRenderer(); ren.SetBackground(0.95, 0.95, 0.96)
    for a in actors:
        ren.AddActor(a)
    for pos, i in (((60, -80, 120), 0.85), ((-80, 40, 60), 0.4), ((0, 100, -40), 0.25)):
        l = vtk.vtkLight(); l.SetPosition(*pos); l.SetFocalPoint(*focal); l.SetIntensity(i); ren.AddLight(l)
    c = ren.GetActiveCamera(); c.SetPosition(*cam_pos); c.SetFocalPoint(*focal); c.SetViewUp(0, 0, 1); c.SetViewAngle(angle)
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(w, h); win.SetMultiSamples(8)
    win.Render()
    g = vtk.vtkWindowToImageFilter(); g.SetInput(win); g.Update()
    p = os.path.join(TMP, f"r{len(os.listdir(TMP))}.png")
    wr = vtk.vtkPNGWriter(); wr.SetFileName(p); wr.SetInputConnection(g.GetOutputPort()); wr.Write()
    return Image.open(p).convert("RGB"), ren


def main():
    fw = FW.body(FW.P85)
    ro, st = rotor()
    HB = FW.HUB_BOSS
    fw = fw.translate((0, 0, HB))
    sc = screws(HB + FW.P["F"] - FW.CB_DEPTH)
    BLACK, ALU, STEEL, COPPER = (0.08, 0.08, 0.09), (0.70, 0.71, 0.74), (0.25, 0.26, 0.28), (0.72, 0.45, 0.20)
    f_fw, f_ro, f_st, f_sc = stl(fw, "fw"), stl(ro, "ro"), stl(st, "st"), stl(sc, "sc")
    W, H = 1100, 1000
    # 左：爆炸
    left, _ = render([actor(f_ro, ALU, 0.7), actor(f_st, COPPER, 0.3), actor(f_fw, BLACK, 0.45, (0, 0, 26)),
                      actor(f_sc, STEEL, 0.8, (0, 0, 52))], (70, -150, 150), (0, 0, 14), W, H, 36)
    # 右：剖面（切过 0° 那颗螺丝，留 y ≥ 0 一半）
    half = cq.Workplane("XY").box(200, 100, 200).translate((0, 50, 0))
    g_fw, g_ro, g_st, g_sc = (stl(s.intersect(half), n + "h") for s, n in ((fw, "fw"), (ro, "ro"), (st, "st"), (sc, "sc")))
    right, _ = render([actor(g_ro, ALU, 0.7), actor(g_st, COPPER, 0.3), actor(g_fw, BLACK, 0.45), actor(g_sc, STEEL, 0.8)],
                      (6, -120, 26), (6, 0, -2), W, H, 30)
    im = Image.new("RGB", (2 * W, H + 120), (242, 242, 245))
    im.paste(left, (0, 120)); im.paste(right, (W, 120))
    d = ImageDraw.Draw(im)
    font = ImageFont.truetype("/usr/share/fonts/opentype/unifont/unifont_jp.otf", 44)
    small = ImageFont.truetype("/usr/share/fonts/opentype/unifont/unifont_jp.otf", 30)
    d.text((40, 30), "爆炸图：3 × M2×6 → 飞轮 → 转子", fill=(20, 20, 20), font=font)
    d.text((W + 40, 30), "剖面：轮毂凸台整面贴住转子", fill=(20, 20, 20), font=font)
    notes = ["① 照灯哥官方：Ø25 × 2 轮毂凸台整面贴住转子顶面，轮毂总厚 6 mm",
             "② 3 个圆孔 Ø2.4（不是长孔）在 Ø12.4 上，3 颗 M2×6 自己对中",
             "③ 沉孔 3.25 深、压紧 2.75 mm，M2×6 进转子 3.25 mm（= 官方件）"]
    for i, t in enumerate(notes):
        d.text((W + 40, H + 120 - 150 + i * 42), t, fill=(30, 30, 30), font=small)
    im.save(OUT)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
