"""飞轮缩小方案对比（12-16）：把 V4 飞轮按直径等比例缩小（厚度不变），看模式 A / C 还剩多少余量。
质量 ∝ s²，惯量 ∝ s⁴（s = 直径 / 120）。"加厚环"方案：黄铜环从 1.0 加到 2.0 mm，把惯量补回来一部分。
运行：python flywheel_size_study.py → 写 flywheel_size_results.md"""
import math
from dataclasses import replace
from pathlib import Path
import pendulum_sizing as ps
import swingup_sim as su
import cart_sim as cs

ROTOR_I = 0.015 * 0.013 ** 2
M0, I0 = 0.0739, 2.013e-4          # V4 Ø120 黄铜环 1.0
MR, IR = 0.0238, 7.05e-5           # 其中黄铜环


def fw(D, ring_t=1.0):
    s = D / 120.0
    m = (M0 - MR) * s ** 2 + MR * s ** 2 * ring_t
    I = (I0 - IR) * s ** 4 + IR * s ** 4 * ring_t
    return m, I


CASES = [("Ø120（现在）", 120, 1.0), ("Ø100", 100, 1.0), ("Ø100 + 2 mm 黄铜环", 100, 2.0), ("Ø90", 90, 1.0),
         ("Ø90 + 2 mm 黄铜环", 90, 2.0), ("Ø80", 80, 1.0)]


def main():
    out = ["# 飞轮缩小方案对比（自动生成）", "", "由 `flywheel_size_study.py` 生成。电机 2208、6 V、摩擦 1.5 mN·m，其余同 V3/V4。"
           "η = 电机实际扭矩 / 名义扭矩（还没实测，所以看 η = 0.5 的列更保守）。", "",
           "| 飞轮 | 质量 | I_w (kg·m²) | 最大可救角 η=1 / 0.5 | 模式 A 起摆到顶 η=1 / 0.5 | 模式 A 起摆最高轮速 | 模式 C 抗推 100°/s |",
           "|---|---|---|---|---|---|---|"]
    for name, D, t in CASES:
        m, I = fw(D, t)
        d = replace(ps.V3, name=name, m_wheel=m, I_w=I + ROTOR_I)
        mr = []
        for eta in (1.0, 0.5):
            de = replace(d, torque_eff=eta, U_limit=6.0, tau_f=0.0015)
            mr.append(ps.max_recoverable(de, ps.Ctrl(*ps.place_poles(de, (2.0, 1.5, 0.3)), hz=500, rate_source="enc")))
        sw, wpk = [], 0
        for eta in (1.0, 0.5):
            r = su.run(replace(d, torque_eff=eta, tau_f=0.0015), 6.0)
            sw.append(f"{r['t_catch']:.1f} s" if r["ok"] and r["t_catch"] is not None else "失败")
            if eta == 1.0:
                wpk = r["w_peak"]
        # 模式 C：把 cart_sim 的摆参数换成这个飞轮再跑抗推
        save = (cs.MGL, cs.JP, cs.IW, cs.ML, cs.M_PEND)
        cs.MGL, cs.JP, cs.IW, cs.ML, cs.M_PEND = d.mgl, d.J_p, d.I_w, d.sum_ml, d.m_rot
        rc = cs.simulate("C", start_deg=0.0, push_at=2.0, push_dps=100.0, t_max=5.0)
        cs.MGL, cs.JP, cs.IW, cs.ML, cs.M_PEND = save
        out.append(f"| {name} | {m*1000:.0f} g | {I:.2e} | {mr[0]:.1f}° / {mr[1]:.1f}° | {' / '.join(sw)} | {wpk:.0f} rad/s | "
                   f"{'OK' if rc.ok else rc.why}，小车最远 {rc.x_peak*1000:.0f} mm |")
    out += ["", "6 V 时反电动势让扭矩归零的轮速约 63 rad/s：起摆最高轮速越接近 63，余量越小。模式 B 不用飞轮，飞轮越轻越好。"]
    txt = "\n".join(out) + "\n"
    Path(__file__).with_name("flywheel_size_results.md").write_text(txt, encoding="utf-8")
    print(txt)


if __name__ == "__main__":
    main()
