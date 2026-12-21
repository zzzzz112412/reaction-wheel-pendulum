"""Cold fit checks. Dimensions in mm. Output is an envelope study, not a drill jig."""
from pathlib import Path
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
    if len(pad) != 2 or not np.allclose(pad, [-62, -55.4], atol=0.01):
        raise ValueError("C23 座面变化")
    for x in (-118, 34):
        hits = line_hits("小车转接板_v2.stl", 2, (x+3.5, -33.1, 0))
        print("C05 Z", hits)
        if len(hits) != 4 or not np.allclose(hits, [-56.6,-52,-32,-27.4], atol=0.01):
            raise ValueError("C05 立耳变化")
    # 12-21: strike-pin holes (M3x8 button) must be 10 deep from both arm end faces, on the delivered v2 plate.
    strike = line_hits("小车转接板_v2.stl", 0, (0, -48.5, -67.5))
    print("C05 撞击钉孔 X", strike)
    if not (np.isclose(strike, -20).any() and np.isclose(strike, -16).any()) or np.isclose(strike, -22).any() or np.isclose(strike, -14).any():
        raise ValueError("C05 撞击钉孔深不是 10")
    for name, length, thickness, shim in (("C23",12,6.6,0), ("C05",10,4.6,0), ("6.6 mm",12,6.6,0)):
        depth = length-thickness-shim
        if not 5 <= depth <= 5.8:
            raise ValueError(name)
        print(f"{name} 伸入 {depth:g}，假设槽唇 2、底深 6，啮合 {depth-2:.1f}，余隙 {6-depth:.1f}")


if __name__ == "__main__":
    fasteners()
