"""带中文标注的说明图：哪些固定、哪些跟小车动。  xvfb-run -a python annotate_rail.py"""
import os
import vtk
from PIL import Image, ImageDraw, ImageFont
import rail_v1 as R
from render_rail import actor, pendulum

HERE = os.path.dirname(os.path.abspath(__file__))
FONT = "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc"
MOVE = (0.95, 0.55, 0.10)      # 跟小车一起动：橙色
FIX_ALU = (0.70, 0.72, 0.75)   # 固定：灰
RAIL = (0.30, 0.55, 0.85)      # 导轨：蓝
DARK = (0.12, 0.12, 0.13)
BELT = (0.05, 0.6, 0.55)       # 皮带：青
CHAIN = (0.6, 0.45, 0.8)
WOOD = (0.62, 0.50, 0.38)


def build(x):
    ren = vtk.vtkRenderer()
    ren.SetBackground(1, 1, 1)
    ren.AddActor(actor(R.box((-450, 360), (R.TABLE_Y - 18, R.TABLE_Y), (-200, -32)), WOOD, 0.55))
    st = R.env_static()
    ren.AddActor(actor(st["2040"], FIX_ALU))
    ren.AddActor(actor(st["MGN12导轨"], RAIL))
    ren.AddActor(actor(st["42步进"], DARK))
    ren.AddActor(actor(st["带轮"], DARK))
    ren.AddActor(actor(st["惰轮"], DARK))
    ren.AddActor(actor(st["G字夹+X"], (0.85, 0.2, 0.2), 0.6))
    ren.AddActor(actor(st["G字夹-X"], (0.85, 0.2, 0.2), 0.6))
    ren.AddActor(actor(st["拖链固定段"], CHAIN))
    for n in ("驱动座", "驱动座盖", "惰轮座", "限位座_+X", "限位座_-X"):
        ren.AddActor(actor(R.PRINTED[n](), DARK))
    ren.AddActor(actor(R.belt(x), BELT))
    for k, v in R.env_moving(x).items():
        ren.AddActor(actor(v, MOVE, 1.0 if k in ("2020小车段", "MGN12H") else 0.55))
    ren.AddActor(actor(R.carriage_plate().translate((x, 0, 0)), MOVE))
    # 拖链动端那一段（示意）
    ren.AddActor(actor(R.box((-30 + x - 120, -6 + x), (R.TABLE_Y, R.TABLE_Y + 15), (-114.75, -101.25)), CHAIN))
    for s, _ in pendulum(x):
        ren.AddActor(actor(s, MOVE))
    return ren


def shoot(ren, cam_pos, focal, up, w, h, ortho=None):
    cam = ren.GetActiveCamera()
    cam.SetPosition(*cam_pos); cam.SetFocalPoint(*focal); cam.SetViewUp(*up)
    if ortho:
        cam.ParallelProjectionOn(); cam.SetParallelScale(ortho)
    ren.ResetCameraClippingRange()
    win = vtk.vtkRenderWindow(); win.SetOffScreenRendering(1); win.AddRenderer(ren); win.SetSize(w, h)
    win.SetMultiSamples(8); win.Render()
    f = vtk.vtkWindowToImageFilter(); f.SetInput(win); f.Update()
    p = "/tmp/_shot.png"
    wr = vtk.vtkPNGWriter(); wr.SetFileName(p); wr.SetInputConnection(f.GetOutputPort()); wr.Write()

    proj_keep = win  # 窗口要活着，WorldToDisplay 才有效

    def proj(pt):
        _ = proj_keep
        ren.SetWorldPoint(pt[0], pt[1], pt[2], 1.0); ren.WorldToDisplay()
        dx, dy, _ = ren.GetDisplayPoint()
        return dx, h - dy
    return Image.open(p).convert("RGB"), proj


def label(img, proj, items, title, legend):
    d = ImageDraw.Draw(img)
    f = ImageFont.truetype(FONT, 30); fs = ImageFont.truetype(FONT, 26); ft = ImageFont.truetype(FONT, 40)
    for text, pt, (ox, oy), col in items:
        px, py = proj(pt)
        tx, ty = px + ox, py + oy
        d.line([(px, py), (tx, ty)], fill=col, width=3)
        d.ellipse([px - 6, py - 6, px + 6, py + 6], fill=col)
        bb = d.textbbox((tx, ty), text, font=f, anchor="mm")
        d.rectangle([bb[0] - 8, bb[1] - 5, bb[2] + 8, bb[3] + 5], fill="white", outline=col, width=3)
        d.text((tx, ty), text, font=f, fill=(20, 20, 20), anchor="mm")
    d.text((30, 20), title, font=ft, fill=(20, 20, 20))
    y = 80
    for col, text in legend:
        d.rectangle([30, y, 70, y + 30], fill=col)
        d.text((85, y + 15), text, font=fs, fill=(20, 20, 20), anchor="lm")
        y += 42
    return img


def c255(c):
    return tuple(int(v * 255) for v in c)


ORANGE, BLUE, GREY, TEAL, PURPLE, RED, BLK = c255(MOVE), c255(RAIL), (110, 110, 120), c255(BELT), c255(CHAIN), (200, 40, 40), (40, 40, 40)
LEGEND = [(ORANGE, "橙色 = 跟小车一起左右移动（整套摆 + 电子舱）"), (BLUE, "蓝色 = 导轨（固定，小车在它上面滑）"),
          (GREY, "灰色 = 2040 铝型材底座（固定，夹在桌边）"), ((30, 30, 32), "黑色 = 电机、驱动座、惰轮座、限位（都固定）"),
          (TEAL, "青色 = 同步带（固定的电机拉着小车走）"), (PURPLE, "紫色 = 拖链（线跟着小车走）")]


def main():
    W, H = 2000, 1250
    out = os.path.join(HERE, "预览")
    # 1. 斜前方
    x = 60
    ren = build(x)
    img, proj = shoot(ren, (420, 380, 760), (-60, -55, -80), (0, 1, 0), W, H)
    items = [
        ("2020 小车段（新，180 长）", (-120 + x, -23, -42), (-250, -200), ORANGE),
        ("滑块 MGN12H", (-45 + x, -52, -30), (200, 150), ORANGE),
        ("转接板（打印）", (-80 + x, -46, -28), (-40, 230), ORANGE),
        ("电子舱 + V4", (-75 + x, 15, -60), (-120, -260), ORANGE),
        ("摆 + 飞轮", (0 + x, 170, 15), (230, -60), ORANGE),
        ("MGN12 导轨", (-250, -56, -36), (30, 230), BLUE),
        ("2040 底座（夹在桌边）", (-330, -62, -32), (-150, 130), GREY),
        ("42 步进电机", (236, -15, -86), (180, -120), BLK),
        ("驱动座（电控盒）", (280, -50, -130), (60, 180), BLK),
        ("惰轮座", (-320, -50, -86), (-60, -160), BLK),
        ("同步带", (100, -55, -80), (170, 130), TEAL),
        ("G 字夹（夹住底座）", (285, -50, -32), (-180, 150), RED),
        ("后伸臂：夹皮带、挂拖链", (-18 + x, -45, -100), (160, -200), ORANGE),
    ]
    img = label(img, proj, items, "导轨小车：哪些固定，哪些跟着动", LEGEND)
    img.save(os.path.join(out, "导轨_说明_斜视.png"))
    # 2. 俯视（正投影）
    ren = build(0)
    img, proj = shoot(ren, (-45, 800, -60), (-45, 0, -60), (0, 0, -1), W, 1100, ortho=330)
    d = ImageDraw.Draw(img)
    f = ImageFont.truetype(FONT, 30)
    a, b = proj((-45 - 150, 0, 75)), proj((-45 + 150, 0, 75))
    d.line([a, b], fill=ORANGE, width=6)
    for p, s in ((a, 1), (b, -1)):
        d.polygon([p, (p[0] + s * 26, p[1] - 14), (p[0] + s * 26, p[1] + 14)], fill=ORANGE)
    d.text(((a[0] + b[0]) / 2, a[1] + 30), "小车行程 ±150 mm（橙色整体一起平移）", font=f, fill=(20, 20, 20), anchor="mm")
    e0, e1 = proj((-420, 0, -32)), proj((340, 0, -32))
    d.line([e0, e1], fill=(150, 100, 60), width=3)
    d.text((e0[0] - 20, e0[1] + 60), "↑ 桌面　　桌沿　　↓ 桌子外面", font=f, fill=(120, 80, 40), anchor="lm")
    items = [
        ("导轨", (-260, 0, -42), (-150, -260), BLUE),
        ("底座 2040", (-370, 0, -60), (-20, -330), GREY),
        ("同步带", (-200, 0, -86), (-130, -230), TEAL),
        ("电机", (236, 0, -86), (110, -200), BLK),
        ("驱动座", (255, 0, -131), (150, 120), BLK),
        ("惰轮", (-320, 0, -86), (-250, -60), BLK),
        ("拖链", (100, 0, -144), (0, 170), PURPLE),
        ("电子舱", (-75, 0, -70), (-60, -330), ORANGE),
        ("摆的转轴（摆在桌子外面转）", (0, 0, 0), (330, 30), ORANGE),
    ]
    img = label(img, proj, items, "俯视图：小车只沿桌沿（左右）移动", [])
    img.save(os.path.join(out, "导轨_说明_俯视.png"))


if __name__ == "__main__":
    main()
