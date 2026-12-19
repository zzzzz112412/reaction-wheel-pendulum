"""更小的飞轮 + 更温和的起摆（12-16 第二轮）：Ø90 / Ø85 / Ø80 / Ø70。
思路：平衡时电压上限从 6 V 提到 12 V（只在被推的一瞬间用到，平时 < 2 V），
起摆时只用 5–7 V 去“荡”，多荡几次，看起来有过程，飞轮转速也低。
运行：python flywheel_small_study.py → 写 flywheel_small_results.md"""
from dataclasses import replace
from pathlib import Path
import pendulum_sizing as ps
import swingup_sim as su
from flywheel_size_study import fw, ROTOR_I

SIZES = (100, 90, 85, 80, 70)
ETAS = (1.0, 0.7, 0.5)
PUMPS = (5.0, 6.0, 6.5, 7.0)
U_BAL = 12.0


def design(D):
    m, I = fw(D)
    return replace(ps.V3, name=f"Ø{D}", m_wheel=m, I_w=I + ROTOR_I, tau_f=0.0015), m, I


def main():
    out = ["# 更小飞轮 + 温和起摆（自动生成）", "",
           f"由 `flywheel_small_study.py` 生成。平衡电压上限 {U_BAL:.0f} V，起摆电压 = 表头。电机 2208（R = 8.25 Ω, KV100），"
           "摩擦 1.5 mN·m。η = 电机实际扭矩 / 名义扭矩。格子里是从静止下垂到接住的时间（30 s 内没接住 = 失败）。", ""]
    hdr = "| 飞轮 | 质量 | 可救角 12 V η=1 / 0.5 | " + " | ".join(f"起摆 {p:g} V η={e:g}" for p in PUMPS for e in ETAS) + " |"
    out += [hdr, "|" + "---|" * (3 + len(PUMPS) * len(ETAS))]
    gains = {}
    for D in SIZES:
        d, m, I = design(D)
        mr = []
        for eta in (1.0, 0.5):
            de = replace(d, torque_eff=eta, U_limit=U_BAL)
            mr.append(ps.max_recoverable(de, ps.Ctrl(*ps.place_poles(de, (2.0, 1.5, 0.3)), hz=500, rate_source="enc")))
        cells = []
        for p in PUMPS:
            for eta in ETAS:
                r = su.run(replace(d, torque_eff=eta), U_BAL, pump_volt=p)
                cells.append(f"{r['t_catch']:.1f} s" if r["ok"] and r["t_catch"] is not None else "失败")
        out.append(f"| Ø{D} | {m*1000:.0f} g | {mr[0]:.1f}° / {mr[1]:.1f}° | " + " | ".join(cells) + " |")
        gains[D] = (ps.place_poles(replace(d, U_limit=U_BAL), (2.0, 1.5, 0.3)), d.mgl, d.J_p)
    out += ["", "## 模式 A 增益（换飞轮时在手机页面填 kA0 / kA1 / kA2）", "",
            "| 飞轮 | kA（固件，弧度制）= [kθ, kθ̇, kω] | mgl (N·m) | J_p (kg·m²) |", "|---|---|---|---|"]
    for D, (k, mgl, jp) in gains.items():
        out.append(f"| Ø{D} | {k[0]*57.29578:.2f}, {k[1]*57.29578:.3f}, {k[2]:.4f} | {mgl:.4f} | {jp:.3e} |")
    # 模式 B / C：把 cart_sim 的摆参数换成 Ø85 再算 LQR 增益、跑起摆和抗推
    import cart_sim as cs
    d, _, _ = design(85)
    cs.MGL, cs.JP, cs.IW, cs.ML, cs.M_PEND = d.mgl, d.J_p, d.I_w, d.sum_ml, d.m_rot
    # 12-19 第 2 轮：从上一版固件增益出发，按含 θ' 滤波 + 飞轮速度滤波、0–24 ms 延时的最坏模重新优化（Nelder-Mead，结果可复现）
    import numpy as np
    kB0 = np.array([[-51.2, -5.3, -64.1, -23.8]])
    kC0 = np.array([[-38.88, -4.751, 41.88, -26.32, -0.1779], [-71.29, -6.772, -156.0, -40.3, -0.1553]])
    (kB, rB), (kC, rC) = cs.gains("B", start=kB0), cs.gains("C", start=kC0)
    # 12-19 第 3 轮评审：公布值（4 位有效数字）就是固件值，最坏模按公布值重算，不再报优化器内部值
    r4 = lambda a: np.array([[float(f"{v:.4g}") for v in row] for row in np.atleast_2d(a)])
    worst = lambda m, K: max(cs.delayed_radius(m, K, n) for n in cs.ROBUST_DELAYS)
    kB, kC = r4(kB), r4(kC)
    rB, rC = worst("B", kB), worst("C", kC)
    rB30, rC30 = cs.delayed_radius("B", kB, 15), cs.delayed_radius("C", kC, 15)
    kB = kB[0]
    cs.FW_GAINS = {"B": np.array([kB]), "C": kC}
    k = gains[85][0]
    out += ["", "固件写法（MomentumCore.h，弧度制）：", "", "```",
            f"kA = {{{k[0]*57.29578:.2f}f, {k[1]*57.29578:.3f}f, {k[2]:.4f}f}}",
            "kB = {" + ", ".join(f"{v:.4g}f" for v in kB) + "}",
            "kC = {{" + ", ".join(f"{v:.4g}f" for v in kC[0]) + "}, {" + ", ".join(f"{v:.4g}f" for v in kC[1]) + "}}",
            f"mgl = {d.mgl:.4f}f, jp = {d.J_p:.4e}f", "```", "",
            f"0–24 ms 小车延时（含 θ' 滤波、模式 C 含 10 ms 飞轮速度滤波）最坏特征值模（按上面公布的 4 位有效数字值算）：B {rB:.6f}，C {rC:.6f}（< 1 稳定）；30 ms 时 B {rB30:.6f}，C {rC30:.6f}。", "", "| Ø85 模式 | 起摆接住 | 小车最远 | 抗推 100°/s |", "|---|---|---|---|"]
    for mode in ("B", "C"):
        r = cs.simulate(mode)
        rp = cs.simulate(mode, start_deg=0.0, push_at=2.0, push_dps=100.0, t_max=5.0)
        out.append(f"| {mode} | {r.t_catch:.1f} s {'OK' if r.ok else r.why} | {r.x_peak*1000:.0f} mm | "
                   f"{'OK' if rp.ok else rp.why}，最远 {rp.x_peak*1000:.0f} mm |")
    out += ["", "12 V 堵转电流 12 / 8.25 ≈ 1.45 A，只在被推后的几十毫秒出现；平衡时 < 0.3 A，起摆时 6.5 V 最多 0.8 A。"]
    # 12-19 第 2 轮评审：换 Ø100 保险飞轮时 B/C 增益和 mgl/jp 也要换（不只 kA）。从 Ø85 的结果出发再优化一次。
    d100, _, _ = design(100)
    cs.MGL, cs.JP, cs.IW, cs.ML, cs.M_PEND = d100.mgl, d100.J_p, d100.I_w, d100.sum_ml, d100.m_rot
    (kB1, _), (kC1, _) = cs.gains("B", start=np.array([kB])), cs.gains("C", start=kC)
    kB1, kC1 = r4(kB1), r4(kC1)
    rB1, rC1 = worst("B", kB1), worst("C", kC1)
    k1 = gains[100][0]
    out += ["", "## Ø100 飞轮的整套参数（固件内置，手机“装的是 Ø100 飞轮”或串口 WHEEL 100 一次切换，不要逐个 SET）", "", "```",
            f"kA = {{{k1[0]*57.29578:.2f}f, {k1[1]*57.29578:.3f}f, {k1[2]:.4f}f}}",
            "kB = {" + ", ".join(f"{v:.4g}f" for v in kB1[0]) + "}",
            "kC = {{" + ", ".join(f"{v:.4g}f" for v in kC1[0]) + "}, {" + ", ".join(f"{v:.4g}f" for v in kC1[1]) + "}}",
            f"mgl = {d100.mgl:.4f}f, jp = {d100.J_p:.4e}f", "```", "",
            f"Ø100 的 0–24 ms 最坏特征值模（按公布值）：B {rB1:.6f}，C {rC1:.6f}。固件里是整套切换：`WHEEL 100`（只在静止时，存 flash，换轮后旧的已存调参作废）。起摆电压 swingVolt 6.5 V 不用改（Ø100 起摆更快）。"]
    cs.MGL, cs.JP, cs.IW, cs.ML, cs.M_PEND = d.mgl, d.J_p, d.I_w, d.sum_ml, d.m_rot
    txt = "\n".join(out) + "\n"
    Path(__file__).with_name("flywheel_small_results.md").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main()
