"""整圈干涉扫描：转动件绕 Z 轴 −180°…+180°（每 5°），对每个静止件算最小距离（python-fcl）。
先跑 build_v4.py 生成 _assembly/。结果写 sweep_v4_results.md。"""
import os, math, numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__))
D = os.path.join(HERE, "_assembly")
ROT = ["fw_body", "fw_accent", "fw_ring", "fw_bolts", "arm", "arm_cover", "motor_base", "motor_bell", "as5600_motor"]
STAT = ["seat", "hood_r", "hood_l", "cap_r", "cap_l", "tray", "v4_board", "v4_parts", "profile", "table", "as5600_pivot"]
NAMES = {"fw_body": "飞轮", "fw_accent": "刻度环", "fw_ring": "金属环", "fw_bolts": "M4 螺栓头", "arm": "摆臂", "arm_cover": "走线槽盖",
         "motor_base": "电机底座", "motor_bell": "电机转子", "as5600_motor": "电机端 AS5600", "seat": "轴承座", "hood_r": "G 夹罩（右）",
         "hood_l": "G 夹罩（左）", "cap_r": "端盖（右）", "cap_l": "端盖（左）", "tray": "V4 托板", "v4_board": "V4 主板",
         "v4_parts": "V4 元件", "profile": "2020 型材", "table": "桌面", "as5600_pivot": "摆角 AS5600"}
load = lambda n: trimesh.load(os.path.join(D, n + ".stl"))
stat = trimesh.collision.CollisionManager()
for n in STAT:
    stat.add_object(n, load(n))
rot = {n: load(n) for n in ROT}
best = {}
for deg in range(-180, 181, 5):
    a = math.radians(deg)
    T = trimesh.transformations.rotation_matrix(a, [0, 0, 1])
    for n, m in rot.items():
        d, pair = stat.min_distance_single(m, transform=T, return_name=True)
        if n not in best or d < best[n][0]:
            best[n] = (d, pair, deg)
lines = ["# V4 整圈干涉扫描（自动生成）", "", "由 `sweep_v4.py` 生成：转动件绕转轴 −180°…+180°，每 5° 一个位置，用 python-fcl 算到所有静止件的最小距离。",
         "G 夹按 v3 的包络（宽 24、竖梁厚 12）加罩子；AS5600 板按 Ø35 估。", "",
         "| 转动件 | 最小距离 | 最近的静止件 | 出现角度 |", "|---|---|---|---|"]
for n in ROT:
    d, pair, deg = best[n]
    lines.append(f"| {NAMES[n]} | {d:.1f} mm | {NAMES.get(pair, pair)} | {deg}° |")
txt = "\n".join(lines) + "\n"
open(os.path.join(HERE, "sweep_v4_results.md"), "w", encoding="utf-8").write(txt)
print(txt)
