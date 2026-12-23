"""打印厂交付包：只放要打的件，按打印方向摆好，数量写进文件名，按盘拼好 3MF，外加一页中文说明。

用法：python3 tools/print_package/make_print_package.py
输出：06_Print_Package/（每次整个重建）

方向规则：每个件给出“贴床那一面”在 CAD 坐标里的朝向（如 '-Y' = 原来朝 −Y 的那面贴床）。
理由写在 PARTS 的说明里；打印厂可以自己切片、自己加支撑，但不要改方向、不要缩放。
"""
import csv, json, shutil, math, sys
from pathlib import Path
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]
CAD = ROOT / "02_CAD"
OUT = ROOT / "06_Print_Package"
EXPECT = (37, 54)    # 现版：37 种 / 54 件（精简版 make_lean_package.py 改成自己的数）
BED = 220.0          # 按 220 × 220 拼盘（大多数 FDM 都放得下；大床的厂可以自己合盘）
GAP = 8.0

# (编号, 文件, 名称, 数量, 贴床面, 填充, 支撑, 说明)
F100, F45 = "100 %", "40–50 % gyroid"
PARTS = [
    # —— 摆本体（V4 外观件）——
    ("A01", "v4/STL/飞轮_v4_D85.STL", "飞轮Ø85", 2, "+Z", F100, "不加", "带刻度的外端面贴床（刻线、窗口斜边都从这面往里切），纹理 PEI 板优先。1 个备用"),
    ("A02", "v4/STL/飞轮_v4_D100.STL", "飞轮Ø100", 1, "+Z", F100, "不加", "保险飞轮，同上"),
    ("A03", "v4/STL/轴承座_v4_压筋.STL", "轴承座_压筋", 2, "-Z", F100, "孔里不加", "孔轴线竖直；6 条压筋不要被“孔洞补偿”改掉。1 个备用"),
    ("A04", "v4/STL/摆臂_v4.STL", "摆臂", 2, "+Z", "6 圈外墙 + 50 %", "Ø8.1 孔里不加", "平放。1 个备用"),
    ("A05", "v4/STL/摆臂_v4_走线槽盖.STL", "走线槽盖", 2, "+Z", F45, "按需", "屋脊朝上。1 个备用"),
    ("A06", "v4/STL/型材端盖_v4.STL", "型材端盖", 2, "+X", F45, "按需", "左右通用"),
    ("A07", "v3/STL/磁铁帽_v3.STL", "磁铁帽", 3, "-Z", F100, "孔里不加", "孔朝上。2 个备用"),
    ("A08", "v3/STL/内圈垫片_v3_T1.0.STL", "内圈垫片T1.0", 2, "-Z", F100, "不加", "厚 1.0 要准。1 个备用"),
    ("A09", "v2/STL/磁铁定心工装_平底.STL", "磁铁定心工装_平底", 1, "-Y", F45, "导向管里不加", "装配工具"),
    ("A10", "v2/STL/磁铁定心工装_带让位.STL", "磁铁定心工装_带让位", 1, "-Y", F45, "导向管里不加", "装配工具"),
    ("A11", "v2/STL/磁铁推杆.STL", "磁铁推杆", 2, "+Y", F45, "不加", "装配工具"),
    # —— 电子舱 ——
    ("B01", "v3/电子舱/STL/电子舱_底壳_v3.STL", "电子舱底壳", 1, "-Z", F45, "按需", "开口朝上"),
    ("B02", "v3/电子舱/STL/电子舱_顶盖_v3.STL", "电子舱顶盖", 1, "-Z", F45, "只加在内侧", "顶面贴床（外观面）"),
    # —— 导轨小车 ——
    ("C01", "rail/STL/驱动座_v1.stl", "驱动座", 1, "-Y", "5 圈外墙 + 40 %", "按需", "底面贴床。贴着步进电机，必须 PETG"),
    ("C02", "rail/STL/驱动座盖_v1.stl", "驱动座盖_带急停塔", 1, "-Y", "5 圈外墙 + 40 %", "塔里不加", "盖面贴床、急停塔朝上（塔顶 Ø22.4 孔是水平面上的孔，无需支撑）"),
    ("C03", "rail/STL/电机板_v1.stl", "电机板", 1, "-Y", "5 圈外墙 + 40 %", "不加", "平放"),
    ("C04", "rail/STL/电机罩_v2.stl", "电机罩", 1, "+Y", "5 圈外墙 + 40 %", "只加外侧下沿", "开口朝上；内壁 4 条挤压筋要保留。外观件，可省"),
    ("C05", "rail/STL/小车转接板_v2.stl", "小车转接板", 1, "-Z", "5 圈外墙 + 50 %", "按需", "后伸臂端面贴床、前沿指针朝上；贴床面小、件高 95，**加 5 mm brim**"),
    ("C06", "rail/STL/惰轮座_v1.stl", "惰轮座", 1, "+Z", "5 圈外墙 + 50 %", "按需", "叉口竖直（不用搭桥）"),
    ("C07", "rail/STL/惰轮隔套_x2_v1.stl", "惰轮隔套", 4, "+Y", F100, "不加", "很小，放在大件旁边。2 用 2 备"),
    ("C08", "rail/STL/皮带压板_v1.stl", "皮带压板", 2, "-Z", F100, "不加", "齿面朝上。1 用 1 备"),
    ("C09", "rail/STL/拖链连接块_v1.stl", "拖链连接块", 2, "-Y", F100, "按需", "平放。1 用 1 备"),
    ("C10", "rail/STL/缓冲座_+X_v1.stl", "缓冲座+X", 1, "-Y", F100, "按需", "受冲击"),
    ("C11", "rail/STL/缓冲座_-X_v1.stl", "缓冲座-X", 1, "-Y", F100, "按需", "受冲击"),
    ("C12", "rail/STL/限位凸轮_+X_v1.stl", "限位凸轮+X", 1, "+Z", F100, "按需", "侧放（斜面轮廓贴床）"),
    ("C13", "rail/STL/限位凸轮_-X_v1.stl", "限位凸轮-X", 1, "+Z", F100, "按需", "侧放（斜面轮廓贴床）"),
    ("C14", "rail/STL/开关支架_+X_v1.stl", "开关支架+X", 2, "+Z", F100, "不加", "侧放：弹片在层平面里弯，不能改方向。1 用 1 备"),
    ("C15", "rail/STL/开关支架_-X_v1.stl", "开关支架-X", 2, "+Z", F100, "不加", "同上。1 用 1 备"),
    ("C16", "rail/STL/缓冲器定位规_v1.stl", "缓冲器定位规", 1, "+X", F100, "不加", "厚 4.15 要准"),
    ("C17", "rail/STL/定位尺_凸轮_+X_v1.stl", "定位尺_凸轮+X", 1, "-Y", F100, "不加", "长度要准"),
    ("C18", "rail/STL/定位尺_凸轮_-X_v1.stl", "定位尺_凸轮-X", 1, "-Y", F100, "不加", "长度要准"),
    ("C19", "rail/STL/定位尺_缓冲座_+X_v1.stl", "定位尺_缓冲座+X", 1, "-Y", F100, "不加", "长度要准"),
    ("C20", "rail/STL/定位尺_缓冲座_-X_v1.stl", "定位尺_缓冲座-X", 1, "-Y", F100, "不加", "长度要准"),
    ("C21", "rail/STL/刻度尺_+X_v2.stl", "刻度尺+X", 1, "+Z", F45, "不加", "刻字面贴床（纹理 PEI），背面定位键朝上。外观件，可省（省了就不买 R17 胶带）"),
    ("C22", "rail/STL/刻度尺_-X_v2.stl", "刻度尺-X", 1, "+Z", F45, "不加", "同上，可省"),
    ("C23", "rail/STL/F夹垫块_v2.stl", "F夹垫块", 2, "+Y", F100, "加在外侧", "顶面贴床、定位键朝上；受压"),
    ("C24", "rail/STL/小车锁块_v1.stl", "小车锁块", 1, "-Y", F45, "按需", "可选件"),
]


def down_to_bed(m, face):
    """把 face（如 '-Y'）朝向的那面转到 −Z（贴床），再放到原点、底面 z = 0。"""
    v = np.zeros(3); v["XYZ".index(face[1])] = 1.0 if face[0] == "+" else -1.0
    T = trimesh.geometry.align_vectors(v, [0, 0, -1])
    m = m.copy(); m.apply_transform(T)
    # 绕 Z 转到占地最小（只试 0/90 度，保持方向可读）
    lo, hi = m.bounds
    if (hi - lo)[1] > (hi - lo)[0]:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, [0, 0, 1]))
    lo, hi = m.bounds
    m.apply_translation([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])
    return m


def bed_contact(m):
    z = m.triangles_center[:, 2]
    sel = (m.face_normals[:, 2] < -0.999) & (z < 0.05)
    return float(m.area_faces[sel].sum())


def overhang(m):
    z = m.triangles_center[:, 2]
    sel = (m.face_normals[:, 2] < -math.cos(math.radians(45))) & (z > 0.3)
    return float(m.area_faces[sel].sum())


def pack(items):
    """简单分层装箱：items = [(名字, mesh)]，按高度排序，返回若干盘。"""
    items = sorted(items, key=lambda t: -(t[1].bounds[1][1] - t[1].bounds[0][1]))
    plates, cur, x, y, row_h = [], [], 0.0, 0.0, 0.0
    for name, m in items:
        w, d = (m.bounds[1] - m.bounds[0])[:2]
        if w > BED or d > BED:
            sys.exit(f"{name} 放不进 {BED} 床")
        if x + w > BED:
            x, y, row_h = 0.0, y + row_h + GAP, 0.0
        if y + d > BED:
            plates.append(cur); cur, x, y, row_h = [], 0.0, 0.0, 0.0
        cur.append((name, m, x + w / 2, y + d / 2))
        x += w + GAP; row_h = max(row_h, d)
    if cur:
        plates.append(cur)
    return plates


def main():
    if OUT.exists():
        shutil.rmtree(OUT)
    (OUT / "STL").mkdir(parents=True)
    (OUT / "3MF").mkdir()
    rows, groups = [], {"实心": [], "常规": []}
    total_v = 0.0
    for pid, rel, name, qty, face, infill, sup, note in PARTS:
        src = CAD / rel
        m = trimesh.load_mesh(src)
        if not m.is_watertight:
            sys.exit(f"{rel} 不封闭")
        m = down_to_bed(m, face)
        fn = f"{pid}_{name}_x{qty}.stl"
        m.export(OUT / "STL" / fn)
        ext = m.bounds[1] - m.bounds[0]
        v = m.volume / 1000.0
        total_v += v * qty
        rows.append(dict(编号=pid, 文件=fn, 名称=name, 数量=qty, 尺寸_mm=f"{ext[0]:.0f}×{ext[1]:.0f}×{ext[2]:.0f}",
                         单件体积_cm3=f"{v:.1f}", 填充=infill, 支撑=sup, 说明=note,
                         贴床面积_mm2=f"{bed_contact(m):.0f}", 悬垂面积_mm2=f"{overhang(m):.0f}", 源文件=rel))
        g = "实心" if infill == F100 else "常规"
        for k in range(qty):
            groups[g].append((f"{pid}_{name}_{k + 1}", m))
    plate_rows = []
    for g, items in groups.items():
        for i, plate in enumerate(pack(items), 1):
            sc = trimesh.Scene()
            for name, m, cx, cy in plate:
                mm = m.copy(); mm.apply_translation([cx, cy, 0])
                sc.add_geometry(mm, node_name=name, geom_name=name)
            fn = f"盘{g}{i}_{len(plate)}件.3mf"
            (OUT / "3MF" / fn).write_bytes(trimesh.exchange.threemf.export_3MF(sc))
            plate_rows.append((fn, g, [n for n, *_ in plate]))
    with (OUT / "零件清单.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    (OUT / "_build.json").write_text(json.dumps(dict(parts=len(rows), pieces=sum(r["数量"] for r in rows),
                                                     volume_cm3=round(total_v, 1), plates=[p[0] for p in plate_rows]),
                                                ensure_ascii=False, indent=1), encoding="utf-8")
    write_sheet(rows, plate_rows, total_v)
    # 回读 3MF：件数必须和清单一致（防止打印厂按 STL 文件名再乘一次）
    n3 = sum(len(trimesh.load(OUT / "3MF" / p[0]).geometry) for p in plate_rows)
    pieces = sum(r["数量"] for r in rows)
    if n3 != pieces or (EXPECT is not None and (len(rows), pieces) != EXPECT):
        sys.exit(f"数量不对：{len(rows)} 种 / {pieces} 件 / 3MF {n3} 件")
    print(f"{len(rows)} 种 / {sum(r['数量'] for r in rows)} 件，约 {total_v:.0f} cm³，{len(plate_rows)} 盘")


def write_sheet(rows, plates, total_v):
    L = ["# 打印说明（飞轮摆，一页）", "",
         "**料：黑色 PETG（哑光黑优先），全部零件同一卷料。不要 PLA。** 单位 mm，**不要缩放**。STL 已经按打印方向摆好（贴床面在 z = 0），请不要改方向；支撑、切片参数由贵厂按下面的要求定。",
         "",
         "| 通用参数 | 要求 |", "|---|---|",
         "| 喷嘴 / 层高 | 0.4 mm / 0.16 mm |",
         "| 外墙 / 顶底 | 5 圈 / 各 6 层 |",
         "| 填充 | 表里写 100 % 的件实心；其余 40–50 % gyroid |",
         "| 热床 | 纹理 PEI 优先（飞轮、刻度尺的外观面贴床） |",
         "| 孔 | 不要开孔洞补偿以外的自动修改；轴承座的压筋、电机罩的挤压筋必须保留 |",
         "",
         f"共 {len(rows)} 种、{sum(r['数量'] for r in rows)} 件，模型体积约 {total_v:.0f} cm³（实际用料约 {total_v * 0.85:.0f}–{total_v * 1.05:.0f} g，一卷 1 kg 够）。",
         "文件名里的 `_x2` = 要打 2 个。`3MF/` 里已经按 220 × 220 床拼好盘（实心件一组、常规件一组），**3MF 已含全部副本，按 3MF 打就不要再按文件名乘数量**。大床可自行合盘。",
         "标“可省”的 3 个外观件（C04 电机罩、C21/C22 刻度尺）不打也能用；C16–C20 是装配定位工具，必须打。",
         "",
         "| 编号 | 文件 | 数量 | 尺寸 | 填充 | 支撑 | 注意 |", "|---|---|---|---|---|---|---|"]
    for r in rows:
        L.append(f"| {r['编号']} | `{r['文件']}` | {r['数量']} | {r['尺寸_mm']} | {r['填充']} | {r['支撑']} | {r['说明']} |")
    L += ["", "**拼盘：** " + "；".join(f"`{p[0]}`" for p in plates), "",
          "**不用打：** 视窗片（激光切亚克力）、黄铜环（激光切）、G 字夹罩、V4 托板 / KP08 转接座（保底件）、旧版轴承座 D16.xx。",
          "", "有疑问请联系下单人，不要自行改模型。"]
    (OUT / "打印说明.md").write_text("\n".join(L) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
