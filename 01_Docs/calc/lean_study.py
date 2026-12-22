"""精简版（12-22）：Ø100 全打印无环飞轮 + 小车限速 0.5 m/s + 母线加一颗 2200 µF/35 V 电容、去掉泄放盒。
算三件事，写 lean_results.md：
  1. 模式 A：可救角、起摆时间、起摆时飞轮最高转速（飞轮质量和惯量取 CAD 实体，PETG 1.27 g/cm³）
  2. 模式 B / C：在 0.5 m/s 限速下重新优化抗延时增益，跑起摆和抗推
  3. 母线电压上界：小车动能全部回灌、零损耗的最坏算法；飞轮按绕组电阻限制的最大回灌功率
运行：python lean_study.py"""
import math
from dataclasses import replace
from pathlib import Path

import numpy as np

import cart_sim as cs
import pendulum_sizing as ps
import swingup_sim as su
from flywheel_size_study import ROTOR_I

# 飞轮_v4 P100N（RIM_Z0 = −8）的 CAD 实体：45.6 g，绕轴 I = 8.23e-5 kg·m²（02_CAD/v4/flywheel_v4.py，OCC 体积积分，PETG 1.27）
M_WHEEL, I_WHEEL = 0.0456, 8.23e-5
U_BAL = 12.0        # 平衡时飞轮电压上限（同现版）
SWING_V = 5.0       # 起摆电压（现版 Ø85 是 6.5；Ø100 无环 5 V 就够，转速更低）
ETAS = (1.0, 0.7, 0.5)
V_MAX = 0.5         # m/s，小车限速（现版 0.7）
WHEEL_TRIP = 85.0   # rad/s，飞轮超速保护（现版 120）

# 母线
V_BUS = 24.0 * 1.01  # GST90A24 输出 24 V ±1 %
C_V4 = 470e-6        # V4 板上 C15
C_TMC = 100e-6       # 步进驱动底板自带（按常见值取，偏小 = 偏保守）
C_ADD = 2200e-6      # 精简版加的一颗（标称 −20 % 也算一遍）
TMC_ABS = 29.0       # TMC2209 VS 绝对最大值
R_PHASE = 8.25       # 2208 绕组（相间）
KV = 100.0           # rpm/V


def design():
    return replace(ps.V3, name="Ø100 无环", m_wheel=M_WHEEL, I_w=I_WHEEL + ROTOR_I, tau_f=0.0015)


def bus_bound(E, C):
    return math.sqrt(V_BUS ** 2 + 2 * E / C)


def main():
    d = design()
    out = ["# 精简版：Ø100 无环飞轮 + 小车限速 + 母线电容（自动生成）", "",
           "由 `lean_study.py` 生成。飞轮按 CAD 实体：45.6 g，I = 8.23e-5 kg·m²（PETG）。电机 2208（R = 8.25 Ω，KV100），"
           f"摩擦 1.5 mN·m，平衡电压上限 {U_BAL:.0f} V，起摆 {SWING_V:.0f} V。η = 电机实际扭矩 / 名义扭矩（没实测，看 0.5 那列）。", "",
           "## 1. 模式 A", "", "| η | 可救角 | 起摆到顶 | 起摆时飞轮最高转速 |", "|---|---|---|---|"]
    wmax = 0.0
    for eta in ETAS:
        de = replace(d, torque_eff=eta, U_limit=U_BAL)
        mr = ps.max_recoverable(de, ps.Ctrl(*ps.place_poles(de, (2.0, 1.5, 0.3)), hz=500, rate_source="enc"))
        r = su.run(replace(d, torque_eff=eta), U_BAL, pump_volt=SWING_V)
        ok = r["ok"] and r["t_catch"] is not None
        wmax = max(wmax, r["w_peak"]) if ok else wmax
        out.append(f"| {eta:g} | {mr:.1f}° | {r['t_catch']:.1f} s |" if ok else f"| {eta:g} | {mr:.1f}° | 失败（{r['why']}） |")
        out[-1] += f" {r['w_peak']:.0f} rad/s |" if ok else " — |"
    k = ps.place_poles(replace(d, U_limit=U_BAL), (2.0, 1.5, 0.3))
    out += ["", f"起摆最高轮速 {wmax:.0f} rad/s，超速保护 wheelTrip 设 {WHEEL_TRIP:.0f}（现版 120）。", "",
            "## 2. 模式 B / C（小车限速 %.1f m/s）" % V_MAX, ""]
    # B / C：摆参数换成无环 Ø100，限速 0.5，从现版 Ø100 的增益出发重新优化
    cs.MGL, cs.JP, cs.IW, cs.ML, cs.M_PEND = d.mgl, d.J_p, d.I_w, d.sum_ml, d.m_rot
    cs.V_MAX = V_MAX
    r4 = lambda a: np.array([[float(f"{v:.4g}") for v in row] for row in np.atleast_2d(a)])
    worst = lambda m, K: max(cs.delayed_radius(m, K, n) for n in cs.ROBUST_DELAYS)
    kB0 = np.array([[-41.86, -4.355, -39.44, -16.68]])
    kC0 = np.array([[-31.81, -3.666, 35.66, -10.27, -0.1438], [-80.82, -8.661, -231.5, -65.96, -0.2882]])
    (kB, _), (kC, _) = cs.gains("B", start=kB0), cs.gains("C", start=kC0)
    kB, kC = r4(kB), r4(kC)
    rB, rC = worst("B", kB), worst("C", kC)
    cs.FW_GAINS = {"B": kB, "C": kC}
    out += ["固件写法（MomentumCore 弧度制，WHEEL 100N）：", "", "```",
            f"kA = {{{k[0] * 57.29578:.2f}f, {k[1] * 57.29578:.3f}f, {k[2]:.4f}f}}",
            "kB = {" + ", ".join(f"{v:.4g}f" for v in kB[0]) + "}",
            "kC = {{" + ", ".join(f"{v:.4g}f" for v in kC[0]) + "}, {" + ", ".join(f"{v:.4g}f" for v in kC[1]) + "}}",
            f"mgl = {d.mgl:.4f}f, jp = {d.J_p:.4e}f", "```", "",
            f"0–24 ms 延时最坏特征值模（按公布值）：B {rB:.6f}，C {rC:.6f}（< 1 稳定）。", "",
            "| 模式 | 起摆加速度 | 起摆接住 | 小车最远 | 最高速度 | 抗推 100°/s |", "|---|---|---|---|---|---|"]
    vpk = 0.0
    for mode in ("B", "C"):
        for a in (5.0, 8.0):
            r = cs.simulate(mode, a_swing=a)
            rp = cs.simulate(mode, start_deg=0.0, push_at=2.0, push_dps=100.0, t_max=5.0)
            vpk = max(vpk, getattr(r, "v_peak", 0.0))
            out.append(f"| {mode} | {a:g} m/s² | {r.t_catch:.1f} s {'OK' if r.ok else r.why} | {r.x_peak * 1000:.0f} mm | "
                       f"{getattr(r, 'v_peak', float('nan')):.2f} m/s | {'OK' if rp.ok else rp.why}，最远 {rp.x_peak * 1000:.0f} mm |")
    # 3. 母线
    m_cart = cs.M_CART + d.m_rot
    out += ["", "## 3. 母线电压（去掉泄放盒的依据）", "",
            f"母线电容：V4 C15 {C_V4 * 1e6:.0f} µF + 驱动底板约 {C_TMC * 1e6:.0f} µF + 加装 {C_ADD * 1e6:.0f} µF。起点 {V_BUS:.2f} V（24 V +1 %）。", "",
            "| 情况 | 回灌能量（上界） | 母线最高（零损耗、电源一点不吸收） |", "|---|---|---|"]
    for v in (V_MAX, 0.7):
        E = 0.5 * m_cart * v ** 2
        for cadd, tag in ((C_ADD, "2200 µF"), (C_ADD * 0.8, "2200 µF −20 %"), (0.0, "不加电容")):
            C = C_V4 + C_TMC + cadd
            out.append(f"| 小车 {v:.1f} m/s 全速急停（{m_cart:.2f} kg），{tag} | {E * 1000:.0f} mJ | {bus_bound(E, C):.1f} V |")
    Ew = 0.5 * (I_WHEEL + ROTOR_I) * WHEEL_TRIP ** 2
    emf = WHEEL_TRIP / (KV * 2 * math.pi / 60)
    out += [f"| 飞轮在超速线 {WHEEL_TRIP:.0f} rad/s 全部动能（不可能全回来，见下） | {Ew * 1000:.0f} mJ | {bus_bound(Ew, C_V4 + C_TMC + C_ADD):.1f} V |", "",
            f"飞轮那一行只是“全部回来”的假想：2208 绕组 {R_PHASE} Ω，反电动势在 {WHEEL_TRIP:.0f} rad/s 时约 {emf:.1f} V，"
            f"能回灌到母线的功率最多 E²/4R = {emf ** 2 / 4 / R_PHASE:.1f} W（再大的制动电流全烧在绕组里，母线反而出电）；"
            "超速或故障时固件把飞轮驱动关掉（滑行），根本不回灌。ESP32 + Wi-Fi 自己一直从母线吃约 0.5–1 W。", "",
            f"判据：TMC2209 电源绝对最大值 {TMC_ABS:.0f} V；V4 上 TPS54302 输入上限 28 V；母线上的每颗电解电容额定 ≥ 35 V。"
            "母线最高值每次小车急停都会出现，是重复的工作电压，不能拿电解电容的浪涌值（额定 × 1.15，只允许偶尔短时）当依据："
            "V4 的 C15 印 25 V 就换成 P9 470 µF / 35 V（Lean_Build 第 4 节），印 35 V 不用动。"]
    txt = "\n".join(out) + "\n"
    Path(__file__).with_name("lean_results.md").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main()
