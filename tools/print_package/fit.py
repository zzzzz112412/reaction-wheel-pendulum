"""Cold fit checks. Dimensions in mm. Output is an envelope study, not a drill jig."""
from pathlib import Path
import cadquery as cq
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]


def line_hits(name, axis, anchor):
    mesh = trimesh.load_mesh(ROOT / "02_CAD/rail/STL" / name)
    p, b, c = mesh.triangles.transpose(1, 0, 2)
    u, v = b-p, c-p
    i, j = (axis+1)%3, (axis+2)%3
    det = u[:, i]*v[:, j]-u[:, j]*v[:, i]
    ok = np.abs(det) > 1e-10
    det, p, u, v = det[ok], p[ok], u[ok], v[ok]
    di, dj = anchor[i]-p[:, i], anchor[j]-p[:, j]
    s = (di*v[:, j]-dj*v[:, i])/det
    h = (dj*u[:, i]-di*u[:, j])/det
    ok = (s >= -1e-8) & (h >= -1e-8) & (s+h <= 1.00000001)
    return np.unique(np.round((p[:, axis]+s*u[:, axis]+h*v[:, axis])[ok], 4))


def fasteners():
    # Check both slot lips. The original internal chamfer lifted the seating faces.
    for sign in (-1, 1):
        for offset in (2.8, 3.1, 3.5):
            tip = offset < 2.9
            a = line_hits("小车转接板_v2.stl", 1, (-70,0,-42+sign*offset))
            b = line_hits("F夹垫块_v2.stl", 1, (7,0,-62+sign*offset))
            if not len(a) or not len(b) or a[-1] != (-41 if tip else -43) or b[0] != (-64 if tip else -62):
                raise ValueError(f"定位键或根部干涉 {a}, {b}")
    # Sample the annulus below the M5 head, outside the through-hole.
    pad = line_hits("F夹垫块_v2.stl", 1, (0.1, 0, -58.5))
    print("C23 Y", pad)
    if len(pad) != 2 or not np.allclose(pad, [-62, -56], atol=0.01):
        raise ValueError("C23 座面变化")
    for x in (-118, 34):
        hits = line_hits("小车转接板_v2.stl", 2, (x+3.5, -33.1, 0))
        print("C05 Z", hits)
        if len(hits) != 4 or not np.allclose(hits, [-56,-52,-32,-28], atol=0.01):
            raise ValueError("C05 立耳变化")
    for name, length, thickness, shim in (("C23",12,6,.5), ("C05",10,4,.5), ("6.6 mm",12,6.6,0)):
        depth = length-thickness-shim
        if not 5 <= depth <= 5.8:
            raise ValueError(name)
        print(f"{name} 伸入 {depth:g}，假设槽唇 2、底深 6，啮合 {depth-2:.1f}，余隙 {6-depth:.1f}")


def box(x, y, z, w, h, d):
    return cq.Workplane("XY").box(w, h, d, centered=False).translate((x,y,z))


def enclosure(out):
    # Project coordinates: Y up. X increases toward drive end. Table top Y=-82.
    tray = box(340,-82,-184,166,58,106).cut(box(343,-79,-181,160,56,100))
    lid = box(340,-24,-184,166,3,106)
    pcb = box(355,-69,-166,50,1.6,70)
    components = box(355,-67.4,-166,50,30,70)
    resistor = box(431,-79,-146,55,18,30)
    cable = box(343,-79,-179,10,40,95)
    objects = dict(tray=tray, lid=lid, board=pcb, parts=components,
                   HS25_envelope=resistor, entry_reserved=cable)
    for x in (358,402):
        for z in (-163,-99):
            objects[f"post{x}_{abs(z)}"] = cq.Workplane("XZ",origin=(x,-69,z)).circle(2.8).extrude(10)
    assy = cq.Assembly(name="P8M_fit_only")
    for key, obj in objects.items():
        for other in list(objects)[:list(objects).index(key)]:
            if obj.val().intersect(objects[other].val()).Volume() > 1e-5:
                raise ValueError((key, other))
        assy.add(obj, name=key)
    assy.export(str(out))
    print("P8M 净空 160×100×55。名义包络互不穿透，含 10 mm 支柱，未模拟孔、引线、热与固定件。")


if __name__ == "__main__":
    target = ROOT / "review-output"
    target.mkdir(exist_ok=True)
    fasteners()
    enclosure(target / "P8M_fit_only.step")
