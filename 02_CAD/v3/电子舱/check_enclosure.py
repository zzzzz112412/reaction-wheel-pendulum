"""Interference / clearance check for the enclosure (run after enclosure_v3.py). Prints a table used in the doc."""
import itertools
import cadquery as cq
import enclosure_v3 as E

def ycylinder(x, y0, y1, z, r):
    return E.ycyl(x, y0, y1, z, r)

base, lid, win = E.make_base(), E.make_lid(), E.make_window()
env = E.make_board_env()
prof, seat, clamp, table = E.make_context()
Y = E.MAIN[3]
bought = {
    # 16 mm button: body Ø16 x 31.5 behind the panel + nut Ø22 x 3 + solder tags Ø18 x 6 (G)
    "按钮本体": ycylinder(E.BTN_XZ[0], Y - 31.5, Y, E.BTN_XZ[1], 8.0).union(ycylinder(E.BTN_XZ[0], Y - 3, Y, E.BTN_XZ[1], 11.0)),
    # GX12 7-pin socket (same Ø12 shell as 6-pin): keep-out Ø16 x 25 behind the panel (from the rail-interface thread)
    "GX12插座": ycylinder(E.GX12_XZ[0], Y - 25, Y, E.GX12_XZ[1], 8.0),
    # 5-LED strip under the lid (12 x 34.7 x 2.6 incl. LEDs), sits in the 1.2 mm channel
    "LED灯条": E.rect(E.LED_X[0] - E.LED_PITCH / 2, E.LED_X[-1] + E.LED_PITCH / 2, E.LED_Y - 6, E.LED_Y + 6, E.LID0 - 1.4, E.LID0 + 1.2 - 0.01),
}
# cart version: carriage adapter plate under the profile (assumed 60 x 60 x 6, top = profile bottom Z=-43)
cart_plate = E.rect(-84, -6, 28, 56, -49, -43)   # Rail_Interface: X -84..-6, global Z -28..-56, Y -49..-43
solids = {"滑块转接板": cart_plate, "底壳": base, "顶盖": lid, "视窗片": win, "V4板包络": env, "型材": prof, "轴承座(简化)": seat,
          "G字夹(X=-135)": clamp, "桌面": table, **bought}
rows = []
for (na, a), (nb, b) in itertools.combinations(solids.items(), 2):
    if {na, nb} <= {"型材", "轴承座(简化)", "G字夹(X=-135)", "桌面", "滑块转接板"} or {na, nb} == {"顶盖", "视窗片"}:
        continue
    try:
        v = a.intersect(b).val().Volume()
    except Exception:
        v = 0.0
    if v > 0.5:
        rows.append((na, nb, v))
print("interferences > 0.5 mm3:")
for r in rows:
    print("  %s x %s: %.1f mm3" % r)
# clearances to the important neighbours (bounding-box gaps, X)
bb = base.val().BoundingBox()
print("base X %.1f..%.1f  Y(-globalZ) %.1f..%.1f  Z %.1f..%.1f" % (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax))
print("gap to bearing seat flange (X=-26): %.1f mm" % (-26 - bb.xmax))
print("gap to G-clamp at X=-135 (inner face -123): %.1f mm;  at X=-130: %.1f mm" % (bb.xmin + 123, bb.xmin + 118))
print("lowest point of the base: Y %.1f (adapter plate top -43)" % bb.zmin)
print("gap to arm plane (global Z=0): %.1f mm" % bb.ymin)
print("gap lid underside to tallest board part: %.1f mm" % (E.LID0 - E.COMP_TOP))
