"""
V3 electronics enclosure (电子舱) for the DengFOC V4 board on the 2020 profile.
Replaces V4托板_v3. CadQuery 2.x.  Run:  python enclosure_v3.py  (writes STL/3MF/DXF/STEP next to this file)

Frame used here (CAD frame):  X = global X (along the table edge),
                              Y = -global Z (positive = toward the table / rear),
                              Z = global Y (up).
Global frame = SolidWorks V3 frame in 02_CAD/v3/api_scripts/j_parts.cs
(origin on the shaft axis at the arm hub inner face, profile top at Y=-23, profile front face Z=-32).
So in this file: profile occupies Y 32..52, Z -43..-23; the arm/flywheel live at Y <= 0.

Values marked (G) are guesses taken from the vendor drawing/photo, to be checked on the real parts.
"""
import os
import cadquery as cq

HERE = os.path.dirname(os.path.abspath(__file__))

# ---------------- board (DengFOC V4, 50 x 50, holes 46 x 46) ----------------
BX, BY = -70.0, 55.0          # board centre (V3 tray had X=-80; moved +10 to clear the G-clamp)
PCB_Z0, PCB_Z1 = -15.0, -13.4  # PCB bottom/top (same as V4板包络)
COMP_TOP = -0.4                # tallest part (470 uF cap / terminals), V4板包络
BX0, BX1 = BX - 25, BX + 25    # -95 .. -45
BY0, BY1 = BY - 25, BY + 25    # 30 (connector edge, faces the arm) .. 80 (antenna edge)
ANT_OVER = 6.2                 # (G) ESP32 module overhang past the rear edge

# connector positions (from the vendor dimension drawing, measured along the edges) (G)
USB_Y = BY1 - 8.7              # USB-C on the -X edge, 8.7 from the antenna edge
USB_Z = PCB_Z1 + 1.6
PWR_Y = BY1 - 40.5             # 2-pin power screw terminal on the -X edge
ENC0_X = (BX0 + 6.5, BX0 + 11.5)
M0_X = (BX0 + 14.0, BX0 + 24.5)
M1_X = (BX0 + 25.5, BX0 + 35.0)
ENC1_X = (BX0 + 37.5, BX0 + 44.0)
GH_Y = (BY1 - 27.0, BY1 - 10.6)  # two GH1.25-4P on the +X edge

# ---------------- enclosure ----------------
T = 2.4                        # wall
FLOOR0, FLOOR1 = -23.0, -20.0  # floor sits on the profile top
SPLIT = 2.0                    # base/lid parting plane
LID0, LID1 = 4.5, 7.5          # lid top plate
R_OUT = 3.0                    # (kept for the small internal fillets)
CH_OUT = 4.5                   # 45-deg facet on the outer vertical edges (echoes the octagon window)

# inner cavity = main box + power bay on the -X side (front part only, clear of the USB-C)
MAIN = (BX0 - 2.0, BX1 + 8.0, 20.0, 100.0)      # x0,x1,y0,y1 -> -97,-37,20,100 (rear wall = I/O panel)
BAY = (MAIN[0] - 10.0, MAIN[0], MAIN[2], 60.0)  # -107,-97,20,60: wire bay in front of the power terminal
CELLAR = (BAY[0], MAIN[1], 54.55, MAIN[3])      # under-floor "cellar" behind the profile, over the table
CELLAR_Z0 = -42.5                               # rests on the table top (Z=-43) with 0.5 mm gap
BTN_XZ = (BX + 6.0, -29.0)     # 16 mm latching metal button with ring LED, on the rear panel (between the standoff columns)
DC_XZ = (BX - 13.0, -30.0)     # DC-099 panel jack (Ø8 hole) on the rear panel

FUSE_YZ = (63.0, -26.0)        # fuse holder axis (Y, Z)
FUSE_SADDLES = (BX - 24.0, BX + 4.0)   # holder spans X -96.5..-48.5
FUSE_SADDLE_HALF = 5.4

PROFILE_Y = (32.0, 52.0)
LEG_F = (26.85, 31.85)
LEG_R = (52.15, 57.15)   # rear leg = thickened cellar front wall

HOLES = [(BX + dx, BY + dy) for dx in (-23, 23) for dy in (-23, 23)]
BOSS_R = 3.5
BOSS_E = BOSS_R - 0.3            # boss centre from the walls (bosses merge 0.3 mm into the walls, clear of the corner facets)
BOSSES = [(MAIN[0] + BOSS_E, MAIN[2] + BOSS_E), (MAIN[1] - BOSS_E, MAIN[2] + BOSS_E),
          (MAIN[0] + BOSS_E, MAIN[3] - BOSS_E), (MAIN[1] - BOSS_E, MAIN[3] - BOSS_E)]

LED_PITCH = 1000.0 / 144       # WS2812B 144 LED/m strip, 5 LEDs = "status bar"
LED_X = [BX + (i - 2) * LED_PITCH for i in range(5)]
LED_Y = 27.6
LED_W = 12.2                   # channel width (strip 12 mm, some sellers 10 mm)


def rect(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def outline(off, z0, z1, r, regions=None):
    """Union of MAIN and BAY rectangles grown by `off`, extruded z0..z1, vertical edges filleted r."""
    regions = regions or (MAIN, BAY)
    s = None
    for R in regions:
        b = rect(R[0] - off, R[1] + off, R[2] - off, R[3] + off, z0, z1)
        s = b if s is None else s.union(b)
    # faceted vertical edges; the facet shrinks with the inward offset so that walls stay 2.4 thick
    c = max(CH_OUT - (T - off) * 0.4142, 0.3)
    try:
        s = s.edges("|Z").chamfer(c)
    except Exception:
        s = s.edges("|Z").fillet(min(c, 0.6))
    return s


def ycyl(x, y0, y1, z, r):
    return cq.Workplane("XZ").center(x, z).circle(r).extrude(-(y1 - y0)).translate((0, y0, 0))


def xslot(x0, x1, y, z, w, h):
    """slot through a wall normal to X, centred at (y, z), w along Y, h along Z, round ends."""
    return (cq.Workplane("YZ").center(y, z).slot2D(w, h, 0) if w >= h else
            cq.Workplane("YZ").center(y, z).slot2D(h, w, 90)).extrude(x1 - x0).translate((x0, 0, 0))


def yslot(y0, y1, x, z, w, h):
    return (cq.Workplane("XZ").center(x, z).slot2D(w, h, 0)).extrude(-(y1 - y0)).translate((0, y0, 0))


# ======================= BASE =======================
def make_base():
    shell = outline(T, FLOOR0, SPLIT, R_OUT + 0.0)
    cellar = rect(CELLAR[0] - T, CELLAR[1] + T, CELLAR[2] - T, CELLAR[3] + T, CELLAR_Z0, FLOOR1).edges("|Z").chamfer(CH_OUT)
    shell = shell.union(cellar)
    cavity = outline(0, FLOOR1, SPLIT + 1, R_OUT - T if R_OUT > T else 0.4)
    base = shell.cut(cavity)
    # cellar cavity, open into the main cavity (the floor over it is removed)
    base = base.cut(rect(MAIN[0], CELLAR[1], CELLAR[2], CELLAR[3], CELLAR_Z0 + 2.4, FLOOR1 + 0.5).edges("|Z").fillet(0.6))
    # the part of the cellar under the -X shelf keeps a roof; it connects to the wire bay through a 10 x 5 hole
    base = base.cut(rect(CELLAR[0], MAIN[0] + 0.5, CELLAR[2], CELLAR[3], CELLAR_Z0 + 2.4, FLOOR0))
    base = base.cut(rect(CELLAR[0], MAIN[0] + 0.5, CELLAR[2], BAY[3], FLOOR0 - 1, FLOOR1 + 0.5))

    # bottom edge chamfer for a lighter look
    base = base.faces("<Z").edges().chamfer(0.8)

    # board standoffs Ø6 x 5, pilot Ø2.1 for M2.5 (tap); the rear two stand on the cellar floor (Ø7 columns)
    for (x, y) in HOLES:
        z0 = FLOOR1 if y < CELLAR[2] else CELLAR_Z0 + 2.4
        r = 3.0 if y < CELLAR[2] else 3.5
        base = base.union(cq.Workplane("XY").center(x, y).circle(r).extrude(PCB_Z0 - z0).translate((0, 0, z0)))
        base = base.cut(cq.Workplane("XY").center(x, y).circle(1.05).extrude(9).translate((0, 0, FLOOR1 - 2)))

    # lid screw bosses Ø7 up to the parting plane, pilot Ø2.5 x 10 (M3 self-tap / tap)
    for (x, y) in BOSSES:
        z0 = FLOOR1 if y < CELLAR[2] else CELLAR_Z0 + 2.4
        base = base.union(cq.Workplane("XY").center(x, y).circle(BOSS_R).extrude(SPLIT - z0).translate((0, 0, z0)))
        base = base.cut(cq.Workplane("XY").center(x, y).circle(1.25).extrude(10.5).translate((0, 0, SPLIT - 10.5)))

    # locating legs on the profile front/back faces, 2 x M5 each into the side slots (like the bearing seat)
    base = base.union(rect(BX - 22, BX + 22, LEG_F[0], LEG_F[1], -38.0, FLOOR0 + 0.01))
    base = base.union(rect(BX - 22, BX + 22, LEG_R[0], LEG_R[1], CELLAR_Z0 + 2.0, FLOOR0 + 0.01))
    for (y0, y1) in (LEG_F, LEG_R):
        for x in (BX - 13, BX + 13):
            base = base.cut(ycyl(x, y0 - 1, y1 + 1, -33.0, 2.75))

    # ---- openings ----
    # USB-C on the -X wall (plug overmold ~12 x 6.5)
    base = base.cut(xslot(MAIN[0] - T - 1, MAIN[0] + 1, USB_Y, USB_Z, 13.0, 7.5))
    # rear I/O panel: 16 mm button (Ø16.2) and DC-099 jack (Ø8.1), with 0.6 mm decor rings
    base = base.cut(ycyl(BTN_XZ[0], MAIN[3] - 1, MAIN[3] + T + 1, BTN_XZ[1], 8.1))
    base = base.cut(ycyl(DC_XZ[0], MAIN[3] - 1, MAIN[3] + T + 1, DC_XZ[1], 4.05))
    for (x, z, r) in ((BTN_XZ[0], BTN_XZ[1], 11.0), (DC_XZ[0], DC_XZ[1], 7.0)):
        ring = cq.Workplane("XZ").center(x, z).circle(r + 0.8).circle(r).extrude(-0.6).translate((0, MAIN[3] + T - 0.6, 0))
        base = base.cut(ring)
    # front cable gate: motor phases + motor-encoder harness, centred on ENC0..M0
    gx = (ENC0_X[0] - 3, M0_X[1] + 3)
    base = base.cut(yslot(MAIN[2] - T - 1, MAIN[2] + 1, (gx[0] + gx[1]) / 2, -14.5, gx[1] - gx[0], 8.0))
    # +X side gate for the short pivot-encoder cable (from the bearing seat back plate)
    base = base.cut(xslot(MAIN[1] - 1, MAIN[1] + T + 1, MAIN[2] + 9.0, -14.5, 10.0, 6.0))
    # rear vents (5 slots) behind the driver stage, away from the antenna strip
    for i in range(7):
        x = BX - 12.6 + i * 4.2
        base = base.cut(cq.Workplane("XZ").center(x, -5.5).slot2D(11, 2.0, 90).extrude(-(T + 2)).translate((0, MAIN[3] - 1, 0)))

    # engraved labels on the rear panel (0.5 deep, read from behind)
    yo = MAIN[3] + T
    pl = cq.Plane(origin=(0, yo - 0.5, 0), xDir=(-1, 0, 0), normal=(0, 1, 0))
    for (txt, x, z, h) in (("PWR", BTN_XZ[0], -15.2, 3.2), ("12V", DC_XZ[0], -15.2, 3.2)):
        t = cq.Workplane(pl).center(-x, z).text(txt, h, 1.0, font="DejaVu Sans", kind="bold")
        base = base.cut(t)
    # accent groove running round the upper shell (1.0 wide x 0.5 deep) at Z = -9
    gr = outline(T + 0.1, -9.5, -8.5, R_OUT).cut(outline(T - 0.5, -10, -8, R_OUT - 0.5))
    base = base.cut(gr)

    # zip-tie bridges behind the gates (strain relief): block with a 3 x 1.6 tunnel
    def tie_bridge(x, y, along_x=True):
        b = rect(x - 4, x + 4, y - 2.5, y + 2.5, FLOOR1 - 0.01, FLOOR1 + 4.0)
        if along_x:
            b = b.cut(rect(x - 5, x + 5, y - 1.5, y + 1.5, FLOOR1 + 1.0, FLOOR1 + 2.6))
        else:
            b = b.cut(rect(x - 1.5, x + 1.5, y - 5, y + 5, FLOOR1 + 1.0, FLOOR1 + 2.6))
        return b
    base = base.union(tie_bridge((gx[0] + gx[1]) / 2, MAIN[2] + 3.5, along_x=False))
    base = base.union(tie_bridge(MAIN[1] - 4.0, MAIN[2] + 16.0, along_x=True))
    # fuse-holder cradle (5x20 inline holder, ~Ø10.5 x 48, lies along X above the rear-leg bolt heads)
    for x in FUSE_SADDLES:
        c = rect(x - 2, x + 2, FUSE_YZ[0] - FUSE_SADDLE_HALF, FUSE_YZ[0] + FUSE_SADDLE_HALF, CELLAR_Z0 + 2.4 - 0.01, FUSE_YZ[1])
        c = c.cut(cq.Workplane("YZ").center(*FUSE_YZ).circle(5.4).extrude(6).translate((x - 3, 0, 0)))
        c = c.cut(rect(x - 3, x + 3, FUSE_YZ[0] - 1.6, FUSE_YZ[0] + 1.6, FUSE_YZ[1] - 7.6, FUSE_YZ[1] - 6.1))  # zip-tie tunnel
        base = base.union(c)
    return base


# ======================= LID =======================
WIN = (BX0 + 3.0, BX1 + 3.0, 36.0, 86.0)   # window aperture x0,x1,y0,y1
WIN_CH = 7.0                                 # corner chamfer (octagon)
WIN_LEDGE = 2.0
WIN_T = 2.0


def octagon(x0, x1, y0, y1, c):
    pts = [(x0 + c, y0), (x1 - c, y0), (x1, y0 + c), (x1, y1 - c), (x1 - c, y1), (x0 + c, y1), (x0, y1 - c), (x0, y0 + c)]
    return cq.Workplane("XY").polyline(pts).close()


def make_lid():
    lid = outline(T, SPLIT, LID1, R_OUT)
    lid = lid.cut(outline(0, SPLIT - 1, LID0, max(R_OUT - T, 0.4)))
    # outer top edge chamfer
    lid = lid.faces(">Z").edges().chamfer(2.2)
    # alignment lip that drops 3 mm into the base (1.2 thick, 0.2 clearance)
    lip = outline(-0.2, SPLIT - 3.0, SPLIT + 0.01, 0.4).union(outline(0.01, SPLIT, LID0 + 0.01, 0.4))
    lip = lip.cut(outline(-1.4, SPLIT - 4, LID0 - 0.01, 0.4))
    for (x, y) in BOSSES:
        lip = lip.cut(cq.Workplane("XY").center(x, y).circle(BOSS_R + 0.5).extrude(10).translate((0, 0, SPLIT - 5)))
    # keep the lip off the cable gates / USB opening region (lip is above them anyway) and off the switch
    lid = lid.union(lip)
    # screw columns from the lid plate down to the parting plane, Ø3.4 through, shallow seat ring for button heads
    for (x, y) in BOSSES:
        lid = lid.union(cq.Workplane("XY").center(x, y).circle(BOSS_R).extrude(LID0 - SPLIT + 0.01).translate((0, 0, SPLIT)))
        lid = lid.cut(cq.Workplane("XY").center(x, y).circle(1.7).extrude(20).translate((0, 0, SPLIT - 5)))
        # no counterbore: black M3 button heads sit proud on the top face as part of the look
        lid = lid.cut(cq.Workplane("XY").center(x, y).circle(3.3).circle(1.7).extrude(0.4).translate((0, 0, LID1 - 0.4)))  # seat ring
    # window: aperture + rebate from the top (window glued flush with the top)
    lid = lid.cut(octagon(*WIN, WIN_CH).extrude(20).translate((0, 0, LID0 - 5)))
    reb = octagon(WIN[0] - WIN_LEDGE, WIN[1] + WIN_LEDGE, WIN[2] - WIN_LEDGE, WIN[3] + WIN_LEDGE, WIN_CH + 0.8)
    lid = lid.cut(reb.extrude(WIN_T + 1).translate((0, 0, LID1 - WIN_T)))
    # accent groove 3 mm outside the window rebate
    g_o = octagon(WIN[0] - WIN_LEDGE - 3.5, WIN[1] + WIN_LEDGE + 3.5, WIN[2] - WIN_LEDGE - 3.5, WIN[3] + WIN_LEDGE + 3.5, WIN_CH + 2.3)
    g_i = octagon(WIN[0] - WIN_LEDGE - 2.5, WIN[1] + WIN_LEDGE + 2.5, WIN[2] - WIN_LEDGE - 2.5, WIN[3] + WIN_LEDGE + 2.5, WIN_CH + 1.9)
    lid = lid.cut(g_o.extrude(1).translate((0, 0, LID1 - 0.5)).cut(g_i.extrude(2).translate((0, 0, LID1 - 1))))
    # wordmark on the rear strip of the lid
    # wordmark on the rear strip of the lid, readable from the table side (rotated 180 deg)
    pl = cq.Plane(origin=(BX, (WIN[3] + WIN_LEDGE + MAIN[3] + T) / 2 + 0.3, LID1 - 0.5), xDir=(-1, 0, 0), normal=(0, 0, 1))
    lid = lid.cut(cq.Workplane(pl).text("MOMENTUM  V3", 3.6, 1.0, font="DejaVu Sans", kind="bold"))
    # light pipes Ø3 (press fit Ø3.05) and the LED-strip channel underneath (10.4 wide, 1.2 deep)
    for x in LED_X:
        lid = lid.cut(cq.Workplane("XY").center(x, LED_Y).circle(1.525).extrude(10).translate((0, 0, LID0 - 2)))
        # small top counter-sink ring so each pipe reads as a "jewel"
        lid = lid.cut(cq.Workplane("XY").center(x, LED_Y).circle(2.6).extrude(0.6).translate((0, 0, LID1 - 0.6)))
    lid = lid.cut(rect(LED_X[0] - 4.0, LED_X[-1] + 4.0, LED_Y - LED_W / 2, LED_Y + LED_W / 2, LID0 - 0.01, LID0 + 1.2))
    # decor: five grooves on the wire-bay roof, 1.0 wide x 0.6 deep ("cooling fin" look)
    for i in range(5):
        y = BAY[2] + 6 + i * 7.0
        lid = lid.cut(rect(BAY[0] + 1.0, BAY[1] - 1.0, y - 0.5, y + 0.5, LID1 - 0.6, LID1 + 1))
    return lid


def make_window():
    w = octagon(*[WIN[0] - WIN_LEDGE + 0.15, WIN[1] + WIN_LEDGE - 0.15, WIN[2] - WIN_LEDGE + 0.15, WIN[3] + WIN_LEDGE - 0.15],
                WIN_CH + 0.8).extrude(WIN_T).translate((0, 0, LID1 - WIN_T))
    return w


# ---------------- reference (not printed): board envelope, profile, seat, clamp ----------------
def make_board_env():
    b = rect(BX0, BX1, BY0, BY1, PCB_Z0, PCB_Z1)
    b = b.union(rect(BX0 + 2, BX1 - 2, BY0 + 2, BY1 - 2, PCB_Z1, PCB_Z1 + 2.0))   # generic SMD parts
    b = b.union(rect(M0_X[0], M1_X[1], BY0, BY0 + 8, PCB_Z1, COMP_TOP))         # motor terminals
    b = b.union(rect(BX0 - 1, BX0 + 9, BY1 - 34, BY1 - 18, PCB_Z1, PCB_Z1 + 10.5))  # 470 uF cap lying down (Ø10)
    b = b.union(rect(BX0, BX0 + 8, PWR_Y - 4, PWR_Y + 4, PCB_Z1, COMP_TOP - 1))  # power terminal
    b = b.union(rect(BX0 - 1, BX0 + 7, USB_Y - 4.5, USB_Y + 4.5, PCB_Z1, PCB_Z1 + 3.3))
    b = b.union(rect(BX0 + 24.6, BX0 + 41.8, BY1 - 15, BY1 + ANT_OVER, PCB_Z1, PCB_Z1 + 3.2))  # ESP32 module
    for xr in (ENC0_X, ENC1_X):
        b = b.union(rect(xr[0], xr[1], BY0 - 4.5, BY0 + 4, PCB_Z1, PCB_Z1 + 4.5))   # SH1.0 plugs incl. mated plug
    for (y0, y1) in ((GH_Y[0], GH_Y[0] + 7.5), (GH_Y[1] - 7.5, GH_Y[1])):
        b = b.union(rect(BX1 - 4, BX1 + 6, y0, y1, PCB_Z1, PCB_Z1 + 5))             # GH1.25 with mated plug
    return b


def make_context():
    prof = rect(-150, 150, PROFILE_Y[0], PROFILE_Y[1], -43, -23)
    seat = rect(-15, 15, 1, 35, -23, 15).union(rect(-26, 26, 31.85, 52.15, -23, -17)).union(rect(-20, 20, 54.5, 58.5, -23, 20))
    clamp = rect(-147, -123, 17, 60, -23, -1)     # G-clamp moved to X=-135
    table = rect(-250, 250, 32, 200, -73, -43)
    return prof, seat, clamp, table


def export_all():
    out_stl = os.path.join(HERE, "STL")
    os.makedirs(out_stl, exist_ok=True)
    base, lid, win = make_base(), make_lid(), make_window()
    env = make_board_env()
    parts = {"电子舱_底壳_v3": base, "电子舱_顶盖_v3": lid, "电子舱_视窗片_v3": win}
    # print orientation: base as is (floor down); lid upside down (top face on the plate); window flat
    printable = {
        "电子舱_底壳_v3": base.translate((-BX, -BY, -FLOOR0 + 19.6)),  # legs/foot go below the floor; slicer adds supports
        "电子舱_顶盖_v3": lid.rotate((0, 0, 0), (1, 0, 0), 180).translate((-BX, BY, LID1)),
        "电子舱_视窗片_v3": win.translate((-BX, -BY, -(LID1 - WIN_T))),
    }
    for n, s in printable.items():
        cq.exporters.export(s, os.path.join(out_stl, n + ".STL"), tolerance=0.01, angularTolerance=0.05)
    # assembly STEP in the global layout (this file's frame) for checking
    asm = cq.Assembly()
    asm.add(base, name="base", color=cq.Color(0.08, 0.08, 0.09))
    asm.add(lid, name="lid", color=cq.Color(0.12, 0.12, 0.14))
    asm.add(win, name="window", color=cq.Color(0.35, 0.25, 0.15, 0.5))
    asm.add(env, name="V4_envelope", color=cq.Color(0.1, 0.5, 0.2))
    asm.save(os.path.join(HERE, "电子舱_装配_v3.step"))
    # window outline for laser-cut acrylic
    cq.exporters.export(win.faces("<Z"), os.path.join(HERE, "电子舱_视窗片_v3_激光切割.dxf"))
    return parts, env


if __name__ == "__main__":
    parts, env = export_all()
    for n, s in parts.items():
        bb = s.val().BoundingBox()
        print(n, "vol %.1f cm3" % (s.val().Volume() / 1000), "bbox", round(bb.xmin, 1), round(bb.xmax, 1), round(bb.ymin, 1), round(bb.ymax, 1), round(bb.zmin, 1), round(bb.zmax, 1))


def export_3mf():
    """One 3MF with the three printed parts laid out side by side in print orientation."""
    import trimesh
    stl = os.path.join(HERE, "STL")
    scene = trimesh.Scene()
    xoff = 0.0
    for n in ("电子舱_底壳_v3", "电子舱_顶盖_v3", "电子舱_视窗片_v3"):
        m = trimesh.load(os.path.join(stl, n + ".STL"))
        m.apply_translation([xoff - m.bounds[0][0], -m.bounds[0][1], -m.bounds[0][2]])
        xoff += m.extents[0] + 10
        scene.add_geometry(m, node_name=n, geom_name=n)
    with open(os.path.join(HERE, "电子舱_v3_打印.3mf"), "wb") as f:
        f.write(trimesh.exchange.threemf.export_3MF(scene))


if __name__ == "__main__":
    export_3mf()
    print("3mf written")
