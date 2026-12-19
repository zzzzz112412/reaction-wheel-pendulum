"""保底版（全成品件 + 激光切割金属板）动力学检查 —— 和主方案 V4 打印飞轮逐项对比。

运行：python fallback_sim.py  → 写 fallback_results.md
质量/惯量来自 02_CAD/fallback/mass_props.json（CadQuery，304 = 7.93、5052 = 2.68 g/cm³），
其余（电机、螺丝、线）同 pendulum_sizing.V3 的假设。模型、控制器、起摆策略和主方案完全一样
（pendulum_sizing.place_poles + swingup_sim.run），所以数字可以直接横向比。
"""
from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path

import pendulum_sizing as ps
import swingup_sim as su

HERE = Path(__file__).parent
MP = json.loads((HERE.parent.parent / "02_CAD" / "fallback" / "mass_props.json").read_text(encoding="utf-8"))

ROTOR_I = 0.015 * 0.013 ** 2      # 2208 转子外壳，同主方案
G = 9.81

# 摆臂端（L = 120 mm 处）除飞轮外的质量：电机 40 g (A) + AS5600 板 3 g + 4×M3×16 4.8 g
# + 4 个 3 mm 尼龙垫柱和调隙垫片 1 g + 3×M2×4 0.3 g
TIP = 0.040 + 0.003 + 0.0048 + 0.001 + 0.0003
WIRES = 0.004                     # 臂上的线 (A)，按 60 mm 处点质量
arm = MP["保底_摆臂_5052_t4"]
ARM_M = arm["mass"] + WIRES
ARM_COM = (arm["mass"] * arm["com"][0] / 1000 + WIRES * 0.060) / ARM_M
ARM_J = arm["I_z"] + WIRES * 0.060 ** 2
# 摆轴上转动的东西：304 轴 Ø8×55 21.7 g、法兰联轴器约 15 g、KP08 内圈 2×6 g、磁铁 —— 质心在轴上，只算进总质量
PIVOT = 0.0217 + 0.015 + 0.012 + 0.0005


def fallback(name: str, m_fw: float, I_fw: float, tau_f=0.0015) -> ps.Design:
    return ps.Design(
        name=name, m_wheel=m_fw, I_w=I_fw + ROTOR_I, m_tip=TIP, L=0.120,
        m_arm=ARM_M, arm_com=ARM_COM, arm_len=math.sqrt(3 * ARM_J / ARM_M),
        m_pivot=PIVOT, overhang=0.025, U_limit=6.0, tau_f=tau_f)


def fw(key):
    v = MP[key]
    return v["mass"], v["I_z"]


def metrics(d: ps.Design):
    mr = []
    for eta in (1.0, 0.5):
        de = replace(d, torque_eff=eta, U_limit=6.0)
        mr.append(ps.max_recoverable(de, ps.Ctrl(*ps.place_poles(de, (2.0, 1.5, 0.3)), hz=500, rate_source="enc")))
    sw, wpk = [], None
    for eta in (1.0, 0.5):
        r = su.run(replace(d, torque_eff=eta), 6.0)
        sw.append(f"{r['t_catch']:.1f} s" if r["ok"] and r["t_catch"] is not None else "失败")
        if eta == 1.0:
            wpk = r["w_peak"]
    return mr, sw, wpk


def main():
    out = ["# 保底版动力学检查（自动生成）", "",
           "由 `fallback_sim.py` 生成。电机 2208、平衡和起摆电压上限 6 V（供电 24 V，固件限压），"
           "500 Hz、摆角用 AS5600 差分。η = 电机实际扭矩 / 名义扭矩（还没实测，η = 0.5 那列更保守）。"
           "“最大可救角”= 静止释放还能救回来的最大倾角；“起摆”= 从下垂静止开始泵能量、接住、3 s 内稳住。", ""]

    # ---- 1. 飞轮选型：激光切割 304 和主方案打印飞轮对比 ----
    out += ["## 1. 飞轮选型（摩擦 1.5 mN·m，同主方案）", "",
            "| 方案 | 飞轮质量 | I_w (kg·m²) | mgl (N·m/rad) | 6 V 静止能顶住 | 最大可救角 η=1 / 0.5 | 起摆到顶 η=1 / 0.5 | 起摆最高轮速 |",
            "|---|---|---|---|---|---|---|---|"]
    cands = [
        ("主方案 V4 打印 Ø100（参考）", 0.051, 9.71e-5, True),
        ("主方案 V4 打印 Ø120（参考）", 0.0739, 2.013e-4, True),
        ("**保底 304 2 mm Ø100（出图）**", *fw("保底_飞轮_D100_304_t2"), False),
        ("**保底 304 2 mm Ø120（出图）**", *fw("保底_飞轮_D120_304_t2"), False),
        ("304 1.5 mm Ø120 轮缘 10", *fw("飞轮_D120_t1.5_rim10.0"), False),
        ("304 3 mm Ø100 轮缘 10", *fw("飞轮_D100_t3.0_rim10.0"), False),
        ("304 3 mm Ø120 轮缘 12", *fw("飞轮_D120_t3.0_rim12.0"), False),
        ("随手买的实心钢盘 Ø100×3（反例）", 7930 * math.pi * 0.05 ** 2 * 0.003, 0.5 * 7930 * math.pi * 0.05 ** 2 * 0.003 * 0.05 ** 2, False),
        ("随手买的实心铝盘 Ø100×5（反例）", 2700 * math.pi * 0.05 ** 2 * 0.005, 0.5 * 2700 * math.pi * 0.05 ** 2 * 0.005 * 0.05 ** 2, False),
    ]
    rows = {}
    for name, m, I, main_struct in cands:
        d = replace(ps.V3, name=name, m_wheel=m, I_w=I + ROTOR_I, tau_f=0.0015) if main_struct else fallback(name, m, I)
        mr, sw, wpk = metrics(d)
        rows[name] = d
        out.append(f"| {name} | {m*1000:.0f} g | {I:.2e} | {d.mgl:.3f} | {ps.hold_angle_deg(d, 6.0):.1f}° | "
                   f"{mr[0]:.1f}° / {mr[1]:.1f}° | {' / '.join(sw)} | {wpk:.0f} rad/s |")
    out += ["", "6 V 时反电动势让扭矩归零的轮速约 63 rad/s，起摆最高轮速越接近 63 余量越小。", ""]

    # ---- 2. KP08 摩擦敏感性 ----
    m120, I120 = fw("保底_飞轮_D120_304_t2")
    out += ["## 2. 轴承摩擦敏感性（KP08 的风险点）", "",
            "主方案按 688ZZ 估 1.5 mN·m。KP08 里是 K08 带座轴承，有的带橡胶密封圈，摩擦可能大 2–4 倍。"
            "用 Ø120 出图飞轮扫一遍。“稳态晃动”= 从 3° 放手后最后 1 s 的倾角 RMS（摩擦大了不会倒，但会来回粘滑抖）；"
            "“自由摆次数”= 不通电、从下垂 45° 放手到幅度 < 3° 的完整来回次数（装好后用它反推摩擦，见文档第 6 节）。", "",
            "| 摆轴摩擦 | 自由摆次数 | 稳态晃动 η=1 | 最大可救角 η=1 / 0.5 | 起摆 6 V η=1 / 0.5 | 起摆 4 V η=1 / 0.5 |",
            "|---|---|---|---|---|---|"]
    for tf in (0.0015, 0.003, 0.006, 0.010):
        d = fallback(f"{tf*1000:.1f}", m120, I120, tau_f=tf)
        c = ps.Ctrl(*ps.place_poles(d, (2.0, 1.5, 0.3)), hz=500, rate_source="enc")
        r3 = ps.simulate(d, c, 3.0)
        wob = f"{r3.final_rms_theta:.2f}°" if r3.fell_at is None else "倒"
        mr, sw6, _ = metrics(d)
        sw4 = []
        for eta in (1.0, 0.5):
            r = su.run(replace(d, torque_eff=eta), 4.0)
            sw4.append(f"{r['t_catch']:.1f} s" if r["ok"] else ("晃 " + r["why"].replace("RMS ", "") if "RMS" in r["why"] else "失败"))
        cyc = ps.swing_cycles(d.mgl, tf)
        out.append(f"| {tf*1000:.1f} mN·m | {cyc:.0f} | {wob} | {mr[0]:.1f}° / {mr[1]:.1f}° | {' / '.join(sw6)} | {' / '.join(sw4)} |")
    out += ["", "最大可救角和起摆的“失败”按主方案同一个严格标准（最后 1 s 倾角 RMS < 1°）判；摩擦 6 mN·m 以上实际是"
            "立得住但抖 1.5° 左右，看着不稳。结论：**摩擦 ≤ 3 mN·m 和主方案一样好**；超过就按文档第 6 节去掉 KP08 密封圈。"
            "3 mN·m、6 V 起摆在 η=1 时接住失败，是因为摩擦让泵能量多泵了几下，飞轮转速冲到 62 rad/s（6 V 反电动势极限 63）"
            "接住时没扭矩了；起摆电压降到 4 V（`SET swingVolt 4`）就都能接住。", ""]

    # ---- 3. 固件参数 ----
    d = fallback("保底 Ø120", m120, I120)
    kp, kd, kw = ps.place_poles(d, (2.0, 1.5, 0.3))
    m100, I100 = fw("保底_飞轮_D100_304_t2")
    d100 = fallback("保底 Ø100", m100, I100)
    kp1, kd1, kw1 = ps.place_poles(d100, (2.0, 1.5, 0.3))
    out += ["## 3. 固件参数（env `momentum`，`RAIL 0`）", "",
            "极点倍数 (2.0, 1.5, 0.3)，和主方案 kA 的来源一样，单位换成固件里的 rad：", "",
            "| 飞轮 | mgl | jp | kA0 (V/rad) | kA1 (V/(rad/s)) | kA2 (V/(rad/s)) |", "|---|---|---|---|---|---|",
            f"| Ø120（默认） | {d.mgl:.4f} | {d.J_p:.3e} | {kp/ps.DEG:.2f} | {kd/ps.DEG:.3f} | {kw:.4f} |",
            f"| Ø100 | {d100.mgl:.4f} | {d100.J_p:.3e} | {kp1/ps.DEG:.2f} | {kd1/ps.DEG:.3f} | {kw1:.4f} |",
            f"| 主方案 V3（固件默认值） | {ps.V3.mgl:.4f} | {ps.V3.J_p:.3e} | 65.52 | 6.805 | 0.2121 |", ""]

    # ---- 4. 摆臂刚度 ----
    E_AL = 69e9
    b_eff, t = 0.018 - 0.008, 0.004   # 减重槽处最窄截面
    I_sec = b_eff * t ** 3 / 12
    M = (m120 + TIP) * G * 0.025
    slope = M * 0.120 / (E_AL * I_sec) / ps.DEG
    defl = M * 0.120 ** 2 / (2 * E_AL * I_sec) * 1000
    out += ["## 4. 摆臂出平面刚度", "",
            f"电机+飞轮质心离臂面约 25 mm，弯矩 {M*1000:.1f} N·mm。5052 铝 4 mm、减重槽处只剩 10 mm 宽（偏保守，按全长都这么窄算）："
            f"端部转角 {slope:.2f}°，挠度 {defl:.2f} mm。主方案树脂臂约 0.5° 级别，铝臂硬得多，飞轮不会蹭到东西。", ""]

    txt = "\n".join(out) + "\n"
    (HERE / "fallback_results.md").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main()
