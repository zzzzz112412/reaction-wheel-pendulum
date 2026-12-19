"""CI engineering evidence for the rail pendulum. Run from repository root."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
CAD = ROOT / "02_CAD"
DOC = ROOT / "01_Docs"
FW = ROOT / "04_Firmware"
OUT = ROOT / "review-output"
OUT.mkdir(exist_ok=True)


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def report(message, warning=False):
    print(("CHECK: " if warning else "") + message, flush=True)
    line = "- " + ("**需复核** " if warning else "") + message + "\n"
    with (OUT / "review.md").open("a", encoding="utf-8") as f:
        f.write(line)
    if os.environ.get("GITHUB_STEP_SUMMARY"):
        with open(os.environ["GITHUB_STEP_SUMMARY"], "a", encoding="utf-8") as f:
            f.write(line)
    if warning and os.getenv("GITHUB_ACTIONS"):
        print("::warning::" + message.replace("%", "%25").replace("\n", "%0A").replace("\r", "%0D"))


def assembly(size):
    os.environ["FLYWHEEL"] = str(size)
    sys.path.insert(0, str(CAD / "整机"))
    import build_full as full
    # Each matrix job has an isolated checkout. A parallel rail job cannot refresh this copy.
    result = full.rail_check_result()
    count = len(full.R.sweep_positions())
    if result is None or result.get("positions") != count:
        report("导轨记录缺失或过期，先在本次整机工作区重跑导轨检查。")
        rail()
        result = full.rail_check_result()
    require(result is not None and result.get("problems") == 0 and result.get("positions") == count,
            "导轨检查缺失、版本不符或存在问题")
    report(f"导轨记录与当前脚本一致，覆盖 {count} 个位置。")
    full.build()
    limits = json.loads(Path(full.OVERLAP_LIMITS).read_text(encoding="utf-8"))
    expected = {"|".join(sorted(pair)) for pair in full.DESIGNED_OVERLAP}
    require(expected and expected <= limits.keys(), "设计重叠上限缺失")
    require(all(math.isfinite(x) and x >= 0 for x in limits.values()), "无效重叠上限")
    mesh = full.meshes()
    require(mesh and all(m.is_volume or m.area > 0 for m in mesh.values()), "空模型")
    static = full.static_check()
    distances = full.sweep(mesh)
    require(distances and all(math.isfinite(v[0]) for v in distances.values()), "无有效扫掠结果")
    require(all(math.isfinite(v) for v in full.DESIGNED_SEEN.values()), "重叠体积异常")
    failures = full.report(distances, static)
    raw = (CAD / "整机/整机_干涉检查.md").read_text(encoding="utf-8")
    (OUT / f"assembly-{size}.md").write_text(raw, encoding="utf-8")
    report(f"Ø{size} 整机 {len(mesh)} 件，最近距离记录 {len(distances)} 组，"
           f"检查器报错 {len(failures)} 项。另核端点、遗漏件和工具路径。", bool(failures))
    require(not failures, "整机干涉或静态检查失败")


def rail():
    sys.path.insert(0, str(CAD / "rail"))
    import rail_v1 as r
    import hashlib
    script = Path(r.__file__)
    digest = hashlib.sha1(script.read_bytes()).hexdigest()
    points = set(r.sweep_positions())
    require(set(range(140, 161)) | set(range(-160, -139)) <= points, "导轨末端扫掠不足")
    issues = r.check(r.env_static())
    require(isinstance(issues, (list, tuple)), "检查未返回有效结果")
    report(f"导轨覆盖 {len(points)} 个位置。检查器报告 {len(issues)} 项。", bool(issues))
    gap = r.SW_OP - r.SW_OP_TOL - (r.CAM_PRESS + 0.3 + r.SW_OF / r.LEAF_K)
    require(math.isfinite(gap), "触发余量无效")
    report(f"按 ±0.3 mm 打印公差筛查，最坏触发余量 {gap:.4f} mm。", gap <= 0)
    pitch = abs(r.DS_SCREWS[1] - r.DS_SCREWS[0])
    report(f"缓冲座孔距 {pitch:.2f} mm，按常规 M5 头径 8.5 mm 筛查，另核实实际头型。", pitch <= 8.5)
    require(not issues, "导轨检查失败")
    require(hashlib.sha1(script.read_bytes()).hexdigest() == digest, "导轨检查期间源码已变更")
    record = {"problems": len(issues), "positions": len(points), "rail_v1_sha1": digest}
    payload = json.dumps(record, indent=1)
    (OUT / "rail_check.json").write_text(payload, encoding="utf-8")
    script.with_name("rail_check.json").write_text(payload, encoding="utf-8")


def sections():
    import csv
    import numpy as np
    import trimesh
    meshes = {}
    changed = []
    with Path(__file__).with_name("sections.csv").open(encoding="utf-8-sig") as source, \
            (OUT / "sections.csv").open("w", encoding="utf-8-sig", newline="") as dest:
        rows = csv.reader(source)
        next(rows)
        table = csv.writer(dest)
        table.writerow(["文件", "方向", "坐标1", "坐标2", "本轮交点 mm", "基线交点 mm"])
        count = 0
        for file, _, _, axis, a, b, previous in rows:
            if not (ROOT / file).is_file():  # 改名 / 删除的件：记为变化并要求人工核实，不让整项任务崩溃
                table.writerow([file, axis, a, b, "文件已不存在", previous])
                changed.append(f"{Path(file).name}（文件已删除或改名）")
                count += 1
                continue
            if file not in meshes:
                meshes[file] = trimesh.load_mesh(ROOT / file)
            # Intersect the line with triangles via projected barycentric coordinates.
            x = "XYZ".index(axis)
            i, j = (x + 1) % 3, (x + 2) % 3
            require(a.startswith("XYZ"[i]+"=") and b.startswith("XYZ"[j]+"="), "截面轴顺序错误")
            t = meshes[file].triangles
            p = t[:, 0]
            u, v = t[:, 1] - p, t[:, 2] - p
            det = u[:, i]*v[:, j] - u[:, j]*v[:, i]
            ok = abs(det) > 1e-10
            p, u, v, det = p[ok], u[ok], v[ok], det[ok]
            di, dj = float(a[2:]) - p[:, i], float(b[2:]) - p[:, j]
            s = (di*v[:, j] - dj*v[:, i]) / det
            h = (dj*u[:, i] - di*u[:, j]) / det
            valid = (s >= -1e-8) & (h >= -1e-8) & (s+h <= 1+1e-8)
            hits = np.unique(np.round((p[:, x] + s*u[:, x] + h*v[:, x])[valid], 4))
            ref = [] if previous == "无交点" else [float(z) for z in previous.split("/")]
            table.writerow([file, axis, a, b, " / ".join(map(str, hits)) or "无交点", previous])
            count += 1
            if len(hits) != len(ref) or not np.allclose(hits, ref, atol=0.01, rtol=0):
                changed.append(f"{Path(file).name} {a} {b}")
            if "小车锁块" in file:
                if len(hits) == 4:
                    margin = min(-31.65 - hits[1], hits[2] + 4.35)
                    report(f"锁块沿 R3 撞击钉包络 [-31.65,-4.35] mm 最小余量 {margin:.3f} mm，须复核本轮包络。", margin <= 0)
                else:
                    report("锁块截面拓扑已变，请重新核算撞击钉包络。", True)
    require(count > 0, "截面基线为空")
    report(f"实交 STL 截面 {count} 条。相对基线（第 4 轮冻结版）变化超过 0.01 mm 或交点数量变化 {changed}。变化须核实设计意图。", bool(changed))


def geometry():
    sections()
    import ezdxf
    import numpy as np
    import trimesh
    sys.path[:0] = [str(CAD / "rail"), str(CAD / "v4")]
    import rail_v1 as r
    import rail_cosmetics as rc
    import flywheel_v4 as wheel
    import parts_v4 as parts
    models = {}
    for name, fn in r.PRINTED.items():
        qty = r.QTY.get(name, 1)
        suffix = f"_x{qty}" if qty > 1 else ""
        models[CAD / f"rail/STL/{name}{suffix}_v1.stl"] = fn
    for name, fn in rc.PARTS.items():
        models[CAD / f"rail/STL/{name}_v2.stl"] = fn
    models[CAD / "v4/STL/轴承座_v4_压筋.STL"] = lambda: parts.seat_v4(16.6, 0, ribs=True)[0]
    models[CAD / "v4/STL/摆臂_v4.STL"] = parts.arm_v4
    models[CAD / "v4/STL/摆臂_v4_走线槽盖.STL"] = parts.arm_cover
    for suffix, p in [("_D85", wheel.P85), ("_D100", wheel.P100), ("", wheel.P)]:
        models[CAD / f"v4/STL/飞轮_v4{suffix}.STL"] = lambda p=p: wheel.body(p)
        drawing = ezdxf.readfile(CAD / f"v4/DXF/飞轮_v4{suffix}_金属环_激光切割.dxf")
        circles = list(drawing.modelspace())
        require(drawing.units == 4 and len(circles) == 8, "DXF 单位或实体数错误")
        expected = [(0, 0, p["RING_RO"]), (0, 0, p["RING_RI"])]
        for i in range(6):
            a = math.pi * i / 3
            expected.append((p["BOLT_R"] * math.cos(a), p["BOLT_R"] * math.sin(a), p["BOLT_D_CLR"] / 2))
        for c in circles:
            require(c.dxftype() == "CIRCLE" and abs(c.dxf.center.z) < 1e-6 and
                    tuple(c.dxf.extrusion) == (0, 0, 1), "DXF 实体或法向错误")
            point = (c.dxf.center.x, c.dxf.center.y, c.dxf.radius)
            nearest = min(expected, key=lambda e: math.dist(e, point))
            require(math.dist(nearest, point) < 0.001, "DXF 几何与 CAD 不一致")
            expected.remove(nearest)
        edge = min(p["RING_RO"] - p["BOLT_R"], p["BOLT_R"] - p["RING_RI"]) - p["BOLT_D_CLR"] / 2
        report(f"Ø{2*p['R_OUT']:g} 铜环最窄边 {edge:.2f} mm", edge <= 0.5)
        require(edge > 0.5, "铜边不足")
    failures = []
    for path, make in models.items():
        m = trimesh.load_mesh(path)
        shape = make().val()
        b = shape.BoundingBox()
        target = [[b.xmin,b.ymin,b.zmin],[b.xmax,b.ymax,b.zmax]]
        delta = np.max(np.abs(m.bounds - target))
        err = abs(m.volume / shape.Volume() - 1)
        print(path.name, "volume", m.volume, "delta_mm", delta, "volume_error", err, "solid", m.is_volume)
        if not (np.isfinite(m.vertices).all() and m.is_volume and delta < 0.15 and err < 0.01):
            failures.append(path.name)
    report(f"检查 {len(models)} 个实交 STL 的封闭性、包围盒及体积。异常 {failures}", bool(failures))
    require(not failures, "STL 几何检查失败")

def electrical():
    main = (FW / "src/momentum_main.cpp").read_text(encoding="utf-8")
    guide = (DOC / "Wiring_Guide.md").read_text(encoding="utf-8")
    svg_path = DOC / "assets/wiring_v3.svg"
    # 第 4 轮收口 S1：旧 SVG 删除，接线以 Wiring_Guide 文字图和接线表为准；没有 SVG 时跳过 SVG 文字比对。
    svg = " ".join(ET.parse(svg_path).getroot().itertext()) if svg_path.is_file() else None
    if svg is None:
        report("无接线 SVG（第 4 轮收口 S1），以 Wiring_Guide 文字图和接线表为准。")
    bom = (ROOT / "05_BOM/BOM_V3.md").read_text(encoding="utf-8")
    pins = {}
    roles = {"kMinusSw": r"[−-]X\s*限位", "kPlusSw": r"\+X\s*限位",
             "kStep": r"\|\s*STEP\s*\|", "kDir": r"\|\s*DIR\s*\|", "kWheelEnable": "使能"}
    for name in ["kMinusSw", "kPlusSw", "kStep", "kDir", "kWheelEnable"]:
        n = int(re.search(r"\b" + name + r"\s*=\s*(\d+)", main)[1])
        pins[name] = n
        token = rf"\bIO\s*{n}(?!\d)"
        require(re.search(token, guide), f"{name} IO{n} 不在接线说明中")
        require(any(re.search(roles[name], row) and re.search(token, row)
                    for row in guide.splitlines()), f"{name} 对应接线行与 IO{n} 不一致")
        if svg is not None and not re.search(token, svg):
            report(f"{name} IO{n} 未在 SVG 文字中检出", True)
    report(f"配置引脚 {pins}。文本筛查不验证实际布线和极性。")
    require(len(set(pins.values())) == len(pins), "关键引脚复用")
    for ref in ("P3", "P5", "P5B", "R11", "R12", "R16"):
        require(re.search(r"^\|\s*" + ref + r"\s*\|", bom, re.M), f"BOM 漏项 {ref}")
    for model in sorted(set(re.findall(r"RXEF\d+", bom + guide))):
        report(f"{model} 在 BOM / 接线表 / SVG 的出现次数为 "
               f"{bom.count(model)} / {guide.count(model)} / {svg.count(model) if svg is not None else '无 SVG'}",
               model == "RXEF150" or any(model not in t for t in (bom, guide) + ((svg,) if svg is not None else ())))
    if svg is not None and "P5B" not in svg:
        report("接线图未标 P5B，核实分叉与拖链上游保护。", True)
    if re.search(r"27\s*V", guide):
        report("接线说明提及 27 V，需核查 V4 整板额定、阈值容差和波形。", True)
    report("支路故障、急停延迟、热降额、回馈和器件额定仍须独立验证。")


def probes():
    lines = (OUT / "probes.txt").read_text(encoding="utf-8").splitlines()
    require(len(lines) == 10, "补充测试输出不完整")
    for line in lines:
        flag = any(x in line for x in (
            "permitLost=1 armed=1", "restored without a new GO: SWINGUP",
            "2 rad/s: 1", "both samples valid: 1", "homed=1",
            "wheelEnable=1", "busy=1", "SEEK", "inconclusive"))
        report(line, flag)


def control():
    import numpy as np
    sys.path.insert(0, str(DOC / "calc"))
    import cart_sim as sim
    header = (FW / "lib/MomentumCore/src/MomentumCore.h").read_text(encoding="utf-8")
    alt = (DOC / "calc/flywheel_small_results.md").read_text(encoding="utf-8").split("## 换 Ø100")[-1]
    require(alt.startswith(" 飞轮"), "请核对 Ø100 参数来源")
    for size, source in ((85, header), (100, alt)):
        sim.use_flywheel(size)
        for mode in ("B", "C"):
            match = re.search(r"\bk" + mode + r"(?:\[\d+\])*\s*=\s*(\{[^;]*?\})\s*(?:;|$)", source, re.M)
            require(match, f"无法读取 {size} 模式 {mode} 增益")
            k = np.atleast_2d(json.loads(re.sub(r"(?<=\d)f", "", match[1]).replace("{","[").replace("}","]")))
            require(k.shape == ((1,4) if mode == "B" else (2,5)), "增益维度错误")
            radii = [sim.delayed_radius(mode, k, i) for i in range(13)]
            require(np.isfinite(radii).all(), "无效特征值")
            report(f"Ø{size} {mode} 0–24 ms 最坏谱半径 {max(radii):.6f}", max(radii) >= 1)
            for delay in (6,10,20,24):
                res = sim.simulate(mode, latency=delay/1000, K=k)
                require(math.isfinite(res.x_peak) and math.isfinite(res.v_peak), "非有限轨迹")
                report(f"Ø{size} {mode} {delay} ms · {res.why} · 最大行程 {res.x_peak*1000:.2f} mm", not res.ok)
                if delay == 10:
                    require(res.ok, "标称延时起摆失败")
            require(max(radii) < 1, "固定延时线性模型失稳")
    report("Ø85 取固件头文件，Ø100 取计算报告。后者不能证明固件已切换轮型。")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    tasks = {"probes": probes, "rail": rail, "geometry": geometry, "electrical": electrical, "control": control,
             "assembly85": lambda: assembly(85), "assembly100": lambda: assembly(100)}
    parser.add_argument("name", choices=tasks)
    task = parser.parse_args().name
    report(f"{task} · {os.getenv('REVIEW_SHA', '本地工作树')} · 仅为工程筛查，实机未放行")
    tasks[task]()
