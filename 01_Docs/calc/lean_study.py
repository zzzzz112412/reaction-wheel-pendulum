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
WHEEL_TRIP = 70.0   # rad/s，飞轮超速保护（现版 120；起摆峰值 50，第 2 轮从 85 降到 70 限制母线回灌上界）

# 母线
V_BUS = 24.0 * 1.03 + 0.1  # GST90A24：电压容差 ±3 %（含线性 / 负载调整），纹波 200 mVpp 取一半
C_V4 = 470e-6        # V4 板上 C15
C_TMC = 100e-6       # 步进驱动底板自带（按常见值取，偏小 = 偏保守）
C_ADD = 3300e-6      # 驱动盒里一颗 3300 µF / 35 V（所有电容一律按 −20 % 算）
C_CART = 3300e-6     # 第 4 轮：小车上 V4 旁边再一颗；两颗都用 3300 是为了开机充电平均电流 < 适配器额定 3.75 A（V4 电源线松脱时飞轮回灌也有大电容接着）
C_TOL = 0.8
TPS_MAX = 28.0       # V4 上 TPS54302 输入范围上限（绝对最大 30 V）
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
    Ec = 0.5 * m_cart * V_MAX ** 2
    Ew = 0.5 * (I_WHEEL + ROTOR_I) * WHEEL_TRIP ** 2
    Ep = d.mgl * (1 - math.cos(math.radians(30)))      # 倒立时摆在判倒（30°）之前能放出的势能
    Ep_all = 2 * d.mgl                                    # 摆从正上方到正下方全部势能（假想）
    emf = WHEEL_TRIP / (KV * 2 * math.pi / 60)
    C1 = (C_V4 + C_CART + C_ADD) * C_TOL            # 第一步：没有步进底板
    C2 = (C_V4 + C_CART + C_TMC + C_ADD) * C_TOL    # 第二步
    CV4 = (C_V4 + C_CART) * C_TOL                   # V4 电源线在驱动盒那头松脱：V4 这边只剩 C15 + 小车电容
    CBOX = (C_TMC + C_ADD) * C_TOL                  # V4 线在小车那头之前断：步进这边只剩底板 + 驱动盒电容
    rows = [
        ("A 第一步（锁车，只有飞轮）", "飞轮从超速线刹到 0、全部动能回灌（上界）", Ew + Ep, C1),
        ("B 小车故障急停", f"小车 + 摆以 {V_MAX} m/s 急停；飞轮驱动关断", Ec + Ep, C2),
        ("C 故障", "同 B：故障时飞轮驱动关断（三相高阻），反电动势低于母线，体二极管不导通", Ec + Ep, C2),
        ("C 正常运行反复制动（上界）", "小车满速 + 飞轮超速线同时全部回灌，零损耗、零负载", Ec + Ew + Ep, C2),
        ("线上开关 P4 断开（未验证）", "电机仍接着两颗电容，能量上界同 C 正常行；开关断开瞬间线缆电感的尖峰没算", Ec + Ew + Ep, C2),
        ("V4 电源线松脱（插不插 USB 都算）", "V4 那边只剩 C15 + 小车上那颗；ESP32 靠它们继续跑、飞轮继续制动，按飞轮全部动能 + 摆判倒前势能", Ew + Ep, CV4),
        ("V4 电源线松脱，步进这边", "步进只剩底板 + 驱动盒那颗；小车 + 摆急停", Ec + Ep, CBOX),
        ("假想：再加摆全部势能", "摆从正上方落到正下方、全部经电机回灌（物理上需要小车被推着走，故障时小车已停）", Ec + Ew + Ep_all, C2),
    ]
    out += ["", "## 3. 母线电压（去掉泄放盒的依据）", "",
            f"起点 {V_BUS:.2f} V（GST90A24 原厂规格：电压容差 ±3 %，纹波 200 mVpp）。电容一律按 −20 %：V4 C15 {C_V4 * 1e6:.0f} µF、"
            f"驱动底板约 {C_TMC * 1e6:.0f} µF（第二步才有）、驱动盒 {C_ADD * 1e6:.0f} µF / 35 V、小车 {C_CART * 1e6:.0f} µF / 35 V。"
            "算法：回灌能量全部进电容，电源不吸收、负载不消耗、绕组和驱动零损耗。"
            "母线高于适配器输出时适配器不出力，所以电容多出来的能量不会超过当时机械能的总和——重复制动也不会一次次累加上去。", "",
            "| 情况 | 说明 | 回灌能量上界 | 有效电容 | 母线最高 |", "|---|---|---|---|---|"]
    for name, desc, E, C in rows:
        if E is None:
            out.append(f"| {name} | {desc} | — | — | ≤ 起点 |")
        else:
            v = bus_bound(E, C)
            out.append(f"| {name} | {desc} | {E * 1000:.0f} mJ | {C * 1e6:.0f} µF | **{v:.1f} V** |")
    out += ["", f"摆在判倒前放出的势能按 30° 算 {Ep * 1000:.0f} mJ；飞轮超速线 {WHEEL_TRIP:.0f} rad/s 时反电动势约 {emf:.1f} V（KV{KV:.0f}），"
            f"远低于 24 V，所以飞轮驱动关断后不会经体二极管回灌。没有电容时 B 是 {bus_bound(Ec + Ep, (C_V4 + C_TMC) * C_TOL):.1f} V（所以电容必须装）。", "",
            f"判据：TMC2209 电源绝对最大值 {TMC_ABS:.0f} V；V4 上 TPS54302 输入上限 {TPS_MAX:.0f} V（绝对最大 30 V）；母线上的每颗电解电容额定 ≥ 35 V。"
            "除“假想”行外都 ≤ 28 V。这是集中电容的零损耗模型，余量是模型值，不是实测；P8 泄放盒留在 #26 作为备选。母线最高值每次小车急停都会出现，是重复的工作电压，不能拿电解电容的浪涌值（额定 × 1.15，只允许偶尔短时）当依据："
            "V4 的 C15 印 35 V 不用动；印 25 V 先停下核实整板母线器件额定，确认后才换成 P9 470 µF / 35 V，整板额定查不清就任何动力模式（包括 A）都不上电（Lean_Build 第 4 节）。", "",
            "两颗 3300 µF 分别放在驱动盒（步进那边）和小车上 V4 旁边（飞轮那边），中间那对 20 AWG 移动线不管哪头断了，两边各自都还有一颗大电容接住回灌（第 4 轮，Codex PR 27）。只覆盖这对移动线断开、两端本地电容仍牢接的情况；V4 / 底板端子或本地电容接头自己松脱不在覆盖内。"
            "24 V 检测（光耦模块）接在驱动盒 WAGO 上，测不到 V4 支路或步进 VM 支路单独松脱；这两种情况靠上表的电容兜住，不算检测覆盖。", "",
            f"开机充电：总电容标称 {(C_V4 + C_TMC + C_ADD + C_CART) * 1e3:.2f} mF，按规格书 50 ms 上升时间线性估算平均 {24 / 0.05 * (C_V4 + C_TMC + C_ADD + C_CART):.1f} A，"
            "低于 3.75 A 额定（只是平均估算，不是峰值证明；明纬过载是打嗝保护，充不上会反复重启，不烧件）。", "",
            "没算进去、留作上电验收的：电容 ESR 和线束电感造成的局部尖峰（电容放在驱动底板旁边、线 ≤ 10 cm）、适配器启动时的真实充电峰值。"]
    txt = "\n".join(out) + "\n"
    Path(__file__).with_name("lean_results.md").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main()
