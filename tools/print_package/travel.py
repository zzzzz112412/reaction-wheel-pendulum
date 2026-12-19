"""Build the reduced print order from #24, with separate laser files and a packing checklist."""
import csv
from collections import Counter
from itertools import combinations
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
import zipfile

import ezdxf
import numpy as np
import trimesh

import make_print_package as base
import fit

ROOT = base.ROOT
OUT = ROOT / "review-output"
EXCLUDE = {"C04", "C21", "C22"}
EXTRA = {"C07": 2, "C08": 1, "C09": 1, "C14": 1, "C15": 1}
LASER = {"F6C": ("v4/DXF/飞轮_v4_D85_金属环_激光切割.dxf", 2, "黄铜1mm"),
         "F6B": ("v4/DXF/飞轮_v4_D100_金属环_激光切割.dxf", 1, "黄铜1mm"),
         "X1": ("v3/电子舱/电子舱_视窗片_v3_激光切割.dxf", 2, "茶色亚克力2mm")}


def check(ok, what):
    if not ok:
        raise ValueError(what)


def read(file):
    with file.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    by_id = {r["编号"]: r for r in rows}
    check(len(rows) == len(by_id), f"编号重复 {file}")
    return by_id


def table(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def laser(path, bom):
    path.mkdir()
    for key, (rel, qty, material) in LASER.items():
        src = base.CAD / rel
        check(int(bom[key]["数量"]) == qty and bom[key]["状态"] == "买", key)
        d = ezdxf.readfile(src)
        check(d.units == 4, f"{key} DXF 应以毫米计")
        ents = list(d.modelspace())
        if key == "X1":
            ends = Counter(tuple(round(v, 5) for v in p) for e in ents
                           for p in (e.dxf.start, e.dxf.end))
            check(ends and set(ends.values()) == {2}, "视窗轮廓开口或重线")
        else:
            radii = [41.4, 35.4] if key == "F6C" else [48.75, 41.7]
            check(len(ents) == 8 and np.allclose(sorted(e.dxf.radius for e in ents),
                                                [1.7]*6 + sorted(radii)), key)
        shutil.copyfile(src, path / f"{key}_{material}_x{qty}.dxf")


def pack(items):
    # Try all existing plates, preserving the print orientation of each part.
    plates = []
    for name, mesh in sorted(items, key=lambda item: -np.prod(item[1].extents[:2])):
        w, h = mesh.extents[:2]
        check(max(w,h) <= 204, name)
        for placed, rects in plates + [([], [])]:
            xs = sorted({0.} | {r+12 for _, _, r, _ in rects})
            ys = sorted({0.} | {t+12 for _, _, _, t in rects})
            point = next(((x,y) for y in ys for x in xs if x+w <= 204 and y+h <= 204 and
                          all(x+w+12 <= l or r+12 <= x or y+h+12 <= b or t+12 <= y
                              for l,b,r,t in rects)), None)
            if point is not None:
                if not placed:
                    plates.append((placed,rects))
                x,y = point
                placed.append((name, mesh, x+w/2, y+h/2))
                rects.append((x, y, x+w, y+h))
                break
    return [p for p,_ in plates]


def verify_plates(path, expected):
    seen = Counter()
    files = sorted(path.glob("*.3mf"))
    for f in files:
        scene = trimesh.load_scene(f)
        boxes = []
        for node in scene.graph.nodes_geometry:
            transform, key = scene.graph[node]
            m = scene.geometry[key].copy().apply_transform(transform)
            lo, hi = m.bounds
            check(abs(lo[2]) < 0.001 and min(lo[:2]) >= 7.99 and max(hi[:2]) <= 212.01, f"{f} 贴床或边距")
            check(m.is_volume, f"{node} 网格无效")
            boxes.append((lo[:2], hi[:2]))
            seen[(len(m.faces), round(m.volume, 0), *np.round(m.extents, 2))] += 1
        for (a, b), (c, d) in combinations(boxes, 2):
            check(np.maximum(c-b, a-d).max() >= 11.99, f"{f} 零件间距")
    check(seen == expected, "拼盘与 STL 数量或几何不一致")
    return len(files)


def build(dest):
    bom = read(ROOT / "05_BOM/BOM_V3.csv")
    original = read(ROOT / "06_Print_Package/零件清单.csv")
    check(set(original) == {p[0] for p in base.PARTS}, "原打印表与模型清单不对应")
    check(set(EXTRA) | EXCLUDE <= original.keys(), "增减项已改名")
    check(all(bom[k]["状态"] == "选" for k in ("M6", "R17")), "重复件仍在必买表")
    check(all(bom[k]["状态"] == "买" for k in ("P7","P8","P8M","R12B","R15C")), "漏项")
    order = dest / "01_打印"
    for sub in ("STL", "3MF"):
        (order / sub).mkdir(parents=True)
    groups = {"实心": [], "常规": []}
    rows, inventory, expected = [], [], Counter()
    before = after = 0
    for pid, rel, name, qty, face, infill, support, note in base.PARTS:
        r = original[pid].copy()
        check((rel, qty, infill) == (r["源文件"], int(r["数量"]), r["填充"]), pid)
        src = ROOT / "06_Print_Package/STL" / r["文件"]
        m = trimesh.load_mesh(src)
        cad = base.down_to_bed(trimesh.load_mesh(base.CAD / rel), face)
        check(m.is_volume and abs(m.bounds[0, 2]) < 0.001, pid)
        check(m.triangles.shape == cad.triangles.shape and
              np.allclose(m.triangles, cad.triangles, atol=0.002, rtol=0), f"{pid} 请从 CAD 重新导出")
        before += m.volume * qty
        if pid in EXCLUDE:
            continue
        qty += EXTRA.get(pid, 0)
        after += m.volume * qty
        filename = f"{pid}_{name}_x{qty}.stl"
        shutil.copyfile(src, order / "STL" / filename)
        r.update(文件=filename, 数量=qty, 单件体积_cm3=f"{m.volume/1000:.3f}")
        if pid in EXTRA:
            r["说明"] += f"。含额外备用 {EXTRA[pid]} 件"
        rows.append(r)
        inventory.append({"编号": pid, "名称": name, "应收": qty, "实收": "", "已试配": ""})
        expected[(len(m.faces), round(m.volume, 0), *np.round(m.extents, 2))] += qty
        for i in range(qty):
            groups["实心" if infill == base.F100 else "常规"].append((f"{pid}_{i+1}", m))
    check(len(rows) == 34 and sum(expected.values()) == 51, "核对新版数量")
    table(order / "零件清单.csv", rows)
    # 8 mm 边距，12 mm 间隔，C05 两侧都能留 5 mm brim。
    plates = []
    for group, items in groups.items():
        for i, plate in enumerate(pack(items), 1):
            scene = trimesh.Scene()
            for key, mesh, x, y in plate:
                scene.add_geometry(mesh.copy().apply_translation([x+8, y+8, 0]), geom_name=key, node_name=key)
            file = f"{group}{i}_{len(plate)}件.3mf"
            (order / "3MF" / file).write_bytes(trimesh.exchange.threemf.export_3MF(scene))
            plates.append((file, group, [q[0] for q in plate]))
    n = verify_plates(order / "3MF", expected)
    base.OUT = order
    base.write_sheet(rows, plates, after/1000)
    base.OUT = ROOT / "06_Print_Package"
    sheet = order / "打印说明.md"
    sheet.write_text("# 随行版 · 共 51 件，按表打一次。3MF 已含所有副本，禁止再按 STL 倍数追加。\n\n"
                     "3MF 只含排布，填充、支撑、C05 的 5 mm brim 须按表设置。C04、C21、C22 已有意省略。\n\n"
                     + sheet.read_text(encoding="utf-8").replace("飞轮、刻度尺", "飞轮").replace("、电机罩的挤压筋", ""), encoding="utf-8")
    laser(dest / "02_激光", bom)
    table(dest / "03_打印点收.csv", inventory)
    table(dest / "04_采购点收.csv", [
        {"编号": k, "名称": r["名称"], "数量": r["数量"], "规格": r["规格要点"], "备注": r["备注"],
         "小计参考元": r["小计(元)"], "已核规格": "", "实收": "", "已装袋": ""}
        for k, r in bom.items() if r["状态"] == "买"])
    fit.fasteners()
    fit.enclosure(dest / "P8M_fit_only.step")
    shutil.copyfile(ROOT / "01_Docs/Travel_Kit.md", dest / "先读.md")
    return f"34 种 / 51 件，{n} 盘，几何体积 {before/1000:.1f} → {after/1000:.1f} cm³，3 份激光图。"


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    with TemporaryDirectory() as tmp:
        dest = Path(tmp)
        msg = build(dest)
        with zipfile.ZipFile(OUT / "Travel-Kit.zip", "w", zipfile.ZIP_DEFLATED) as z:
            for file in sorted(dest.rglob("*")):
                if file.is_file():
                    z.write(file, file.relative_to(dest).as_posix())
        print(msg)
