"""
起摆 + 顶端接住 的整段仿真（只用标准库，复用 pendulum_sizing 的模型）

运行:  python swingup_sim.py   → 写 swingup_results.md

过程：从下垂（θ = 180°）静止开始。
  1) 起摆：按能量泵浦，U = -Umax·sgn(θ')，直到摆的能量够到顶；够了以后 U = 0 让它滑上去。
  2) 接住：|θ| < 20° 时切换到平衡控制器（pendulum_sizing.place_poles 的增益），
     平衡阶段电压上限 = 同一个 Umax。
成功 = 切换后 3 s 内不倒（|θ| < 25°），最后 1 s 倾角 RMS < 1°。
仿真包含反电动势、摩擦、AS5600 量化（平衡阶段角速度用编码器差分）。
"""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import pendulum_sizing as ps

DEG = ps.DEG


CATCH_DEG = 25.0      # = 固件 Limits::catchAngle 0.436 rad（12-19 第 2 轮：原来 20°）
RATE_ALPHA = 0.3      # = 固件 hw::kRateAlpha（原来 0.22）


def run(d: ps.Design, Umax: float, catch_deg=CATCH_DEG, t_max=30.0, dt=2e-4, energy_margin=1.02, trace=None, pump_volt=None):
    """pump_volt：起摆时用的电压（默认 = Umax）。小一点 = 每次踹得轻、多荡几次，飞轮转速也更低。"""
    Upump = Umax if pump_volt is None else pump_volt
    d = replace(d, U_limit=Umax)
    kp, kd, kw = ps.place_poles(d, (2.0, 1.5, 0.3))
    th, thd, w = math.pi - 0.02, 0.0, 0.0
    t = 0.0
    phase = "pump"
    t_catch = None
    w_at_catch = None
    w_peak = 0.0
    Ts = 1 / 500.0
    t_next = 0.0
    U = 0.0
    prev = None
    rate = 0.0
    west = 0.0
    aw = Ts / (0.01 + Ts)
    tail = []
    E_top = d.mgl  # 以竖直为势能零点：E = ½J θ'² + mgl(cosθ - 1) + mgl
    while t < t_max:
        a = (th + math.pi) % (2 * math.pi) - math.pi  # 到竖直的角度，-180..180
        if t >= t_next - 1e-12:
            if phase == "pump":
                E = 0.5 * d.J_p * thd ** 2 + d.mgl * math.cos(a)
                if abs(a) < catch_deg * DEG:
                    phase = "balance"
                    t_catch = t
                    w_at_catch = w
                    prev = None
                elif E < E_top * energy_margin:
                    U = -Upump * (1 if thd > 0 else -1) if abs(thd) > 1e-3 else Upump
                else:
                    U = 0.0
            if phase == "balance":
                meas = round((a / DEG) / ps.AS5600_STEP_DEG) * ps.AS5600_STEP_DEG
                if prev is not None:
                    rate += RATE_ALPHA * ((meas - prev) / Ts - rate)
                else:
                    rate = thd / DEG
                prev = meas
                west += aw * (w - west)
                U = max(-Umax, min(Umax, kp * meas + kd * rate + kw * west))
            t_next += Ts
            if trace is not None:
                trace.append((t, th, 0.0, w))

        def f(th_, thd_, w_):
            tau = d.a * (U - d.Kt * w_)
            fr = d.tau_f * math.tanh(thd_ / 0.01)
            thdd = (d.mgl * math.sin(th_) - tau - fr) / d.J_p
            return thd_, thdd, tau / d.I_w - thdd

        k1 = f(th, thd, w)
        k2 = f(th + dt / 2 * k1[0], thd + dt / 2 * k1[1], w + dt / 2 * k1[2])
        k3 = f(th + dt / 2 * k2[0], thd + dt / 2 * k2[1], w + dt / 2 * k2[2])
        k4 = f(th + dt * k3[0], thd + dt * k3[1], w + dt * k3[2])
        th += dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        thd += dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        w += dt / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])
        t += dt
        w_peak = max(w_peak, abs(w))
        if phase == "balance":
            a = (th + math.pi) % (2 * math.pi) - math.pi
            if abs(a) > 25 * DEG:
                return dict(ok=False, why="接住失败", t_catch=t_catch, w_catch=w_at_catch, w_peak=w_peak)
            if t - t_catch > 2.0:
                tail.append(a / DEG)
            if t - t_catch > 3.0:
                rms = math.sqrt(sum(x * x for x in tail) / len(tail))
                return dict(ok=rms < 1.0, why=f"RMS {rms:.2f}°", t_catch=t_catch, w_catch=w_at_catch, w_peak=w_peak)
    return dict(ok=False, why="30 s 内没摆到顶", t_catch=t_catch, w_catch=w_at_catch, w_peak=w_peak)


def with_weights(n: int, m_each: float, r: float, label: str) -> ps.Design:
    base = ps.V2
    return replace(base, name=label, m_wheel=base.m_wheel + n * m_each, I_w=base.I_w + n * m_each * r ** 2)


def main():
    configs = [
        replace(ps.V2, name="V2 不加配重"),
        with_weights(6, 0.0035, 0.055, "V2 + 6×M4 (21 g)"),
        with_weights(12, 0.0035, 0.055, "V2 + 12×M4 (42 g)"),
        with_weights(12, 0.0058, 0.055, "V2 + 12×M5 (70 g)"),
        replace(ps.CURRENT_HEAVY, name="原飞轮 192 g", tau_f=0.0015),
    ]
    out = ["# 起摆 + 顶端接住 仿真结果（自动生成）", "",
           "由 `swingup_sim.py` 生成。条件：转轴摩擦 1.5 mN·m，平衡阶段用编码器差分 500 Hz。η = 实际/名义电机扭矩。"
           "配重按螺栓 + 螺母装在半径 55 mm 处（M4 一套约 3.5 g，M5 一套约 5.8 g）。", "",
           "| 飞轮配置 | I_w (kg·m²) | mgl (N·m/rad) | η | 电压 | 到顶用时 | 到顶时飞轮转速 | 全程最高转速 | 平衡最大可救角（同配置、同 η、6 V） | 结果 |",
           "|---|---|---|---|---|---|---|---|---|---|"]
    for eta in (1.0, 0.5, 0.3):
        for d0 in configs:
            d = replace(d0, torque_eff=eta)
            mr = ps.max_recoverable(replace(d, U_limit=6.0, tau_f=0.0015),
                                    ps.Ctrl(*ps.place_poles(replace(d, U_limit=6.0), (2.0, 1.5, 0.3)), hz=500, rate_source="enc"))
            for U in (6.0, 8.0, 12.0):
                r = run(d, U)
                tc = f"{r['t_catch']:.1f} s" if r["t_catch"] is not None else "—"
                wc = f"{abs(r['w_catch']):.0f} rad/s" if r["w_catch"] is not None else "—"
                res = ("成功" if r["ok"] else "失败") + f"（{r['why']}）"
                out.append(f"| {d.name} | {d.I_w:.2e} | {d.mgl:.3f} | {eta:g} | {U:.0f} V | {tc} | {wc} | {r['w_peak']:.0f} rad/s | {mr:.1f}° | {res} |")
    out.append("")
    out.append("反电动势让扭矩归零的转速：6 V ≈ 63 rad/s，8 V ≈ 84，12 V ≈ 126 rad/s。到顶时飞轮转速越接近这个值，接住时可用的扭矩越少。")
    text = "\n".join(out) + "\n"
    Path(__file__).with_name("swingup_results.md").write_text(text, encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
