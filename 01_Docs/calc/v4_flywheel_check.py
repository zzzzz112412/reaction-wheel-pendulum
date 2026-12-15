"""V4 飞轮（黄铜环 + 镂空辐条）对动力学的影响：和 V3（飞轮_v2）逐项对比。
质量和惯量来自 02_CAD/v4/flywheel_v4.py（CadQuery，树脂 1.2、黄铜 8.5、M4×8 钢螺栓 1.6 g/颗）。
运行：python v4_flywheel_check.py  → 写 v4_flywheel_results.md"""
import math
from dataclasses import replace
from pathlib import Path
import pendulum_sizing as ps
import swingup_sim as su

ROTOR_I = 0.015 * 0.013 ** 2          # 转子外壳，同 V3
V4_FW = {
    "V4 黄铜环 1.0（默认）": (0.0739, 2.013e-4),
    "V4 不锈钢环 1.0": (0.0739 - 0.0238 + 0.0238 * 7.93 / 8.5, 2.013e-4 - 7.05e-5 * (1 - 7.93 / 8.5)),
    "V4 打印环（不装金属）": (0.0739 - 0.0238 + 0.0238 * 1.2 / 8.5, 2.013e-4 - 7.05e-5 * (1 - 1.2 / 8.5)),
}


def main():
    cfgs = [replace(ps.V3, name="V3（飞轮_v2）")]
    for n, (m, I) in V4_FW.items():
        cfgs.append(replace(ps.V3, name=n, m_wheel=m, I_w=I + ROTOR_I))
    out = ["# V4 飞轮对动力学的影响（自动生成）", "",
           "由 `v4_flywheel_check.py` 生成。结构、电机、摩擦（1.5 mN·m）都和 V3 相同，只换飞轮。", "",
           "| 飞轮 | 飞轮质量 | I_w (kg·m²) | mgl (N·m/rad) | 6 V 静止能顶住 | 最大可救角 η=1 / 0.5 | 起摆到顶 η=1 / 0.5 / 0.3（6 V） | 起摆最高轮速 η=1 |",
           "|---|---|---|---|---|---|---|---|"]
    for d in cfgs:
        mr = []
        for eta in (1.0, 0.5):
            de = replace(d, torque_eff=eta, U_limit=6.0, tau_f=0.0015)
            mr.append(ps.max_recoverable(de, ps.Ctrl(*ps.place_poles(de, (2.0, 1.5, 0.3)), hz=500, rate_source="enc")))
        su_t = []
        wpk = None
        for eta in (1.0, 0.5, 0.3):
            r = su.run(replace(d, torque_eff=eta, tau_f=0.0015), 6.0)
            su_t.append(f"{r['t_catch']:.1f} s" if r["ok"] and r["t_catch"] is not None else "失败")
            if eta == 1.0:
                wpk = r["w_peak"]
        out.append(f"| {d.name} | {d.m_wheel*1000:.1f} g | {d.I_w:.2e} | {d.mgl:.3f} | {ps.hold_angle_deg(d, 6.0):.1f}° | "
                   f"{mr[0]:.1f}° / {mr[1]:.1f}° | {' / '.join(su_t)} | {wpk:.0f} rad/s |")
    out += ["", "6 V 时反电动势让扭矩归零的轮速约 63 rad/s。"]
    text = "\n".join(out) + "\n"
    Path(__file__).with_name("v4_flywheel_results.md").write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
