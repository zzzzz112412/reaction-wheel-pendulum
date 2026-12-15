"""整圈干涉扫描（小车版）：
1) 转动件绕转轴 −180°…+180°（每 5°），对小车上的货物（轴承座、型材段、端盖、托板/主板…）算最小距离；
2) 小车在 x = −150…+150（每 25 mm）各位置，转动件（再整圈转）和货物对固定件（2040 导轨座、导轨、步进电机、
   惰轮、G 字夹和夹罩、桌面）算最小距离。
先跑 build_v4.py 生成 _assembly/。结果写 sweep_v4_results.md。"""
import os, math, numpy as np, trimesh
HERE = os.path.dirname(os.path.abspath(__file__))
D = os.path.join(HERE, "_assembly")
ROT = ["fw_body", "fw_ring", "fw_bolts", "arm", "arm_cover", "motor_base", "motor_bell", "as5600_motor"]
CARGO = ["seat", "profile", "cap_r", "cap_l", "tray", "v4_board", "v4_parts", "as5600_pivot", "adapter"]   # 滑块本来就骑在导轨上，不查
FIXED = ["base2040", "rail", "stepper", "driver_box", "idler", "limit_sw", "table", "clamp_r", "clamp_l", "hood_r", "hood_l"]
NAMES = {"fw_body": "飞轮", "fw_ring": "金属环", "fw_bolts": "M4 螺栓头", "arm": "摆臂", "arm_cover": "走线槽盖",
         "motor_base": "电机底座", "motor_bell": "电机转子", "as5600_motor": "电机端 AS5600", "seat": "轴承座",
         "hood_r": "G 夹罩（右）", "hood_l": "G 夹罩（左）", "cap_r": "端盖（右）", "cap_l": "端盖（左）", "tray": "V4 托板",
         "v4_board": "V4 主板", "v4_parts": "V4 元件", "profile": "2020 小车段", "table": "桌面", "as5600_pivot": "摆角 AS5600",
         "carriage": "MGN12H 滑块", "adapter": "滑块转接板", "base2040": "2040 导轨座", "rail": "MGN12 导轨",
         "stepper": "步进电机", "driver_box": "驱动座/电控盒", "idler": "惰轮座", "limit_sw": "限位开关", "clamp_r": "G 字夹（右）", "clamp_l": "G 字夹（左）"}
load = lambda n: trimesh.load(os.path.join(D, n + ".stl"))
rot = {n: load(n) for n in ROT}
cargo_m = {n: load(n) for n in CARGO}
cargo = trimesh.collision.CollisionManager()
for n, m in cargo_m.items():
    if n in ("carriage", "adapter", "profile"):
        continue     # 这几个和轴承座/托板本来就贴着，不参与“转动件 ↔ 货物”
    cargo.add_object(n, m)
fixed = trimesh.collision.CollisionManager()
for n in FIXED:
    fixed.add_object(n, load(n))


def upd(best, key, d, pair, where):
    if key not in best or d < best[key][0]:
        best[key] = (d, pair, where)


b1, b2, b3 = {}, {}, {}
for deg in range(-180, 181, 5):
    R = trimesh.transformations.rotation_matrix(math.radians(deg), [0, 0, 1])
    for n, m in rot.items():
        d, pair = cargo.min_distance_single(m, transform=R, return_name=True)
        upd(b1, n, d, pair, f"{deg}°")
for x in range(-150, 151, 25):
    T = trimesh.transformations.translation_matrix([x, 0, 0])
    for n, m in cargo_m.items():
        d, pair = fixed.min_distance_single(m, transform=T, return_name=True)
        upd(b3, n, d, pair, f"x = {x}")
    for deg in range(-180, 181, 10):
        R = T @ trimesh.transformations.rotation_matrix(math.radians(deg), [0, 0, 1])
        for n, m in rot.items():
            d, pair = fixed.min_distance_single(m, transform=R, return_name=True)
            upd(b2, n, d, pair, f"x = {x}, {deg}°")
L = ["# V4 整圈干涉扫描（小车版，自动生成）", "",
     "由 `sweep_v4.py` 生成。导轨部分按 `01_Docs/Rail_Interface.md` v1：2040 导轨座、MGN12 导轨、42 步进、惰轮都是外购件包络；"
     "G 字夹按 v3 包络（宽 24、竖梁厚 12）加罩子；AS5600 板按 Ø35 估。", "",
     "## 1. 转动件 ↔ 小车上的货物（±180°，每 5°）", "", "| 转动件 | 最小距离 | 最近的 | 出现在 |", "|---|---|---|---|"]
for n in ROT:
    d, p, w = b1[n]; L.append(f"| {NAMES[n]} | {d:.1f} mm | {NAMES.get(p, p)} | {w} |")
L += ["", "## 2. 转动件 ↔ 固定件（小车 x = −150…+150 每 25 mm，每个位置 ±180° 每 10°）", "",
      "| 转动件 | 最小距离 | 最近的 | 出现在 |", "|---|---|---|---|"]
for n in ROT:
    d, p, w = b2[n]; L.append(f"| {NAMES[n]} | {d:.1f} mm | {NAMES.get(p, p)} | {w} |")
L += ["", "## 3. 小车上的货物 ↔ 固定件（x = −150…+150 每 25 mm）", "", "| 货物 | 最小距离 | 最近的 | 出现在 |", "|---|---|---|---|"]
for n in CARGO:
    d, p, w = b3[n]; L.append(f"| {NAMES[n]} | {d:.1f} mm | {NAMES.get(p, p)} | {w} |")
txt = "\n".join(L) + "\n"
open(os.path.join(HERE, "sweep_v4_results.md"), "w", encoding="utf-8").write(txt)
print(txt)
