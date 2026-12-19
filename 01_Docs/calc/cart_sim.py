"""
导轨小车 + 飞轮摆（一台机器三种模式）的仿真。需要 numpy。

运行:  python cart_sim.py   → 写 cart_results.md

模式：
  A  小车锁定，只用飞轮（= 项目一，模型和 swingup_sim.py 相同，这里不重复）
  B  飞轮电机断开（不出力），小车起摆 + 小车平衡（经典小车倒立摆）
  C  小车起摆，小车 + 飞轮一起平衡

模型（θ 从竖直向上量，向 +X 倒为正；u = 小车加速度 m/s²，向 +X 为正）：
    J_p θ'' = mgl·sinθ − Σml·u·cosθ − τ − τ_f·sgn(θ')
    I_w (θ'' + ω') = τ,   τ = a·(U − Kt·ω)
步进电机按“给定加速度”建模：控制器输出 u，经过加速度/速度限幅后积分成小车速度和位置
（不丢步的前提下步进电机就是这样工作的）。摆的参数全部取 pendulum_sizing.V3。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

import pendulum_sizing as ps

DEG = math.pi / 180.0
G = 9.81
D = ps.V3
MGL, JP, IW, ML = D.mgl, D.J_p, D.I_w, D.sum_ml
A_MOT, KT = D.a, D.Kt
TAU_F = 1.5e-3
M_PEND = D.m_rot

# 导轨 / 步进电机参数（Rail_Interface.md）
TS = 0.002            # 控制周期 500 Hz
A_MAX = 15.0          # m/s²，步进加速度上限（固件里也设这个）
V_MAX = 1.0           # m/s
X_SOFT = 0.140        # m，软件限位
X_HARD = 0.155        # m，硬限位开关
M_CART = 0.75         # kg，小车段 + 电子舱 + V4 + 转接板 + 滑块 + 轴承座 + 拖链一半（摆另算）；12-16 按 Design_Review 的重量清单从 0.60 改成 0.75
PULLEY_R = 20 * 2e-3 / (2 * math.pi)  # GT2 20 齿节圆半径 6.37 mm
U_WHEEL = 6.0         # V，飞轮电压上限（同项目一）


def lin(mode: str):
    """连续线性模型。状态 [θ, θ', x, x', ω]，输入 [u, U]。"""
    A = np.zeros((5, 5))
    B = np.zeros((5, 2))
    A[0, 1] = 1
    A[1, 0] = MGL / JP
    A[1, 4] = A_MOT * KT / JP
    B[1, 0] = -ML / JP
    B[1, 1] = -A_MOT / JP
    A[2, 3] = 1
    B[3, 0] = 1
    # ω' = τ/I_w − θ''
    A[4, :] = -A[1, :]
    A[4, 4] += -A_MOT * KT / IW
    B[4, :] = -B[1, :]
    B[4, 1] += A_MOT / IW
    if mode == "B":
        idx_s, idx_u = [0, 1, 2, 3], [0]
    else:
        idx_s, idx_u = [0, 1, 2, 3, 4], [0, 1]
    return A[np.ix_(idx_s, idx_s)], B[np.ix_(idx_s, idx_u)]


def c2d(A, B, T):
    n, m = B.shape
    M = np.zeros((n + m, n + m))
    M[:n, :n], M[:n, n:] = A * T, B * T
    E = np.eye(n + m)
    term = np.eye(n + m)
    for k in range(1, 30):
        term = term @ M / k
        E = E + term
    return E[:n, :n], E[:n, n:]


def dlqr(Ad, Bd, Q, R):
    P = Q.copy()
    for _ in range(20000):
        K = np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)
        Pn = Q + Ad.T @ P @ (Ad - Bd @ K)
        if np.max(np.abs(Pn - P)) < 1e-12 * max(1.0, np.max(np.abs(P))):
            P = Pn
            break
        P = Pn
    return np.linalg.solve(R + Bd.T @ P @ Bd, Bd.T @ P @ Ad)


LATENCY = 0.006       # s，小车加速度指令从算出来到电机真的执行的延时（FastAccelStepper 前瞻 4 ms + RMT 排队）
RATE_ALPHA = 0.3      # 固件里 θ' 的一阶滤波系数（momentum_main.cpp kRateAlpha）
ROBUST_DELAYS = (0, 2, 4, 6, 8)  # 控制周期数：增益要在 0–16 ms 小车延时内都稳定


def lqr_gains(mode: str):
    A, B = lin(mode)
    Ad, Bd = c2d(A, B, TS)
    if mode == "B":
        Q = np.diag([1 / (1 * DEG) ** 2, 1 / (30 * DEG) ** 2, 1 / 0.03 ** 2, 1 / 0.3 ** 2])
        R = np.diag([1 / 6.0 ** 2])
    else:
        Q = np.diag([1 / (1 * DEG) ** 2, 1 / (30 * DEG) ** 2, 1 / 0.03 ** 2, 1 / 0.3 ** 2, 1 / 60.0 ** 2])
        R = np.diag([1 / 6.0 ** 2, 1 / 3.0 ** 2])
    return dlqr(Ad, Bd, Q, R)


def delayed_radius(mode: str, K, n_delay: int) -> float:
    """闭环离散系统的最大特征值模：小车指令延时 n_delay 个周期，θ' 按固件那样一阶滤波。
    状态 = [对象状态, 上一拍 θ 测量, 滤波后的 θ', 延时队列]。< 1 才稳定。"""
    A, B = lin(mode)
    Ad, Bd = c2d(A, B, TS)
    n = Ad.shape[0]
    N = n + 2 + n_delay

    def step(xa):
        z = xa[:n].copy()
        z[1] = (1 - RATE_ALPHA) * xa[n + 1] + RATE_ALPHA * (z[0] - xa[n]) / TS
        u = -K @ z
        queue = list(xa[n + 2:]) + [u[0]]
        u = u.copy()
        u[0] = queue.pop(0)
        return np.r_[Ad @ xa[:n] + Bd @ u, z[0], z[1], queue]

    F = np.array([step(e) for e in np.eye(N)]).T
    return float(np.max(np.abs(np.linalg.eigvals(F))))


def gains(mode: str):
    """抗延时增益（12-19 外部评审 #13）：纯 LQR 增益在零延时下稳定，但小车只要晚 2 ms 执行，
    模式 B 就发散（最大特征值模 1.024）。这里从 LQR 出发，用 Nelder-Mead 直接最小化
    0–16 ms 延时下闭环最大特征值模的最坏值。需要 scipy。返回 (K, 最坏模)。"""
    from scipy.optimize import minimize

    K0 = lqr_gains(mode)
    shape = K0.shape
    if mode == "B":
        K0 = K0 * 0.25  # LQR 太硬，从软一点的地方开始收敛更快

    def worst(k):
        return max(delayed_radius(mode, k.reshape(shape), d) for d in ROBUST_DELAYS)

    r = minimize(worst, K0.ravel(), method="Nelder-Mead",
                 options=dict(maxiter=6000, xatol=1e-3, fatol=1e-7, adaptive=True))
    return r.x.reshape(shape), float(r.fun)


@dataclass
class Result:
    ok: bool
    why: str
    t_catch: float
    x_peak: float
    v_peak: float
    a_peak: float
    f_peak: float
    rms_deg: float
    x_end: float


def simulate(mode: str, a_swing=6.0, start_deg=180.0, push_at=None, push_dps=0.0, t_max=8.0, dt=2e-4, trace=None,
             latency=LATENCY, K=None):
    """trace: 传一个 list 进来，每个控制周期追加 (t, θ, x, 飞轮相对角速度)，给动画用。
    latency: 小车加速度指令的执行延时（秒，按控制周期取整）。"""
    if K is None:
        K, _ = gains(mode)
    queue = [0.0] * int(round(latency / TS))
    th, thd, x, xd, w = (start_deg * DEG - 1e-3), 0.0, 0.0, 0.0, 0.0
    phase = "pump" if abs(start_deg) > 25 else "balance"
    t, t_next, t_catch = 0.0, 0.0, (0.0 if phase == "balance" else None)
    u = U = 0.0
    prev = None
    rate = 0.0
    x_pk = v_pk = a_pk = f_pk = 0.0
    tail = []
    pushed = False
    while t < t_max:
        a_up = (th + math.pi) % (2 * math.pi) - math.pi
        if push_at is not None and not pushed and t >= push_at:
            thd += push_dps * DEG
            pushed = True
        if t >= t_next - 1e-12:
            meas = round((a_up / DEG) / ps.AS5600_STEP_DEG) * ps.AS5600_STEP_DEG * DEG
            d_meas = (meas - prev + math.pi) % (2 * math.pi) - math.pi if prev is not None else 0.0  # 过 ±180° 时别跳
            rate = thd if prev is None else rate + RATE_ALPHA * (d_meas / TS - rate)
            prev = meas
            if phase == "pump":
                if abs(a_up) < 25 * DEG:
                    phase, t_catch = "balance", t
                else:
                    E = 0.5 * JP * rate ** 2 + MGL * (math.cos(meas) - 1)  # 顶端为 0，底端 −2mgl
                    s = rate * math.cos(meas)
                    pump = -a_swing * max(-1.0, min(1.0, -E / (0.3 * MGL))) * (1 if s > 0 else -1)
                    if abs(rate) < 0.05 and abs(meas) > 170 * DEG:
                        pump = a_swing  # 从静止下垂时先推一下
                    u = pump - 40.0 * x - 10.0 * xd  # 让小车别跑远
                    U = 0.0
            if phase == "balance":
                s = [meas, rate, x, xd] + ([w] if mode == "C" else [])
                v = -K @ np.array(s)
                u = float(v[0])
                U = float(max(-U_WHEEL, min(U_WHEEL, v[1]))) if mode == "C" else 0.0
            u = max(-A_MAX, min(A_MAX, u))
            queue.append(u)
            u = queue.pop(0)  # 电机执行的是 latency 之前算出来的指令
            t_next += TS
            if trace is not None:
                trace.append((t, th, x, w))

        ua = 0.0 if (xd >= V_MAX and u > 0) or (xd <= -V_MAX and u < 0) else u

        def f(s_):
            th_, thd_, w_ = s_
            tau = A_MOT * (U - KT * w_) if (mode == "C" and phase == "balance") else 0.0  # 起摆时飞轮驱动关断
            fr = TAU_F * math.tanh(thd_ / 0.01)
            thdd = (MGL * math.sin(th_) - ML * ua * math.cos(th_) - tau - fr) / JP
            return np.array([thd_, thdd, tau / IW - thdd])

        y = np.array([th, thd, w])
        k1 = f(y); k2 = f(y + dt / 2 * k1); k3 = f(y + dt / 2 * k2); k4 = f(y + dt * k3)
        thdd = k1[1]
        th, thd, w = y + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        xd += ua * dt
        x += xd * dt
        t += dt
        # 皮带拉力 = 小车加速 + 摆对转轴的水平力
        F = M_CART * ua + M_PEND * ua + ML * (thdd * math.cos(th) - thd ** 2 * math.sin(th))
        x_pk, v_pk, a_pk, f_pk = max(x_pk, abs(x)), max(v_pk, abs(xd)), max(a_pk, abs(ua)), max(f_pk, abs(F))
        if abs(x) > X_HARD:
            return Result(False, f"撞硬限位 x={x*1000:.0f} mm", t_catch or -1, x_pk, v_pk, a_pk, f_pk, float("nan"), x)
        a_up = (th + math.pi) % (2 * math.pi) - math.pi
        if phase == "balance":
            if abs(a_up) > 30 * DEG:
                return Result(False, "接住后倒了", t_catch, x_pk, v_pk, a_pk, f_pk, float("nan"), x)
            if t > t_max - 1.0:
                tail.append(a_up)
    if t_catch is None:
        return Result(False, "没到顶", -1, x_pk, v_pk, a_pk, f_pk, float("nan"), x)
    if len(tail) < 400:
        return Result(False, "到顶太慢（8 s 内没稳住 1 s）", t_catch, x_pk, v_pk, a_pk, f_pk, float("nan"), x)
    rms = math.sqrt(sum(a * a for a in tail) / len(tail)) / DEG
    return Result(True, "OK", t_catch, x_pk, v_pk, a_pk, f_pk, rms, x)


def main():
    out = ["# 导轨小车仿真结果（cart_sim.py 生成）", ""]
    out.append(f"摆参数取 pendulum_sizing.V3：mgl = {MGL:.3f} N·m，J_p = {JP*1e3:.2f}e-3 kg·m²，"
               f"Σml = {ML*1e3:.1f} g·m，不稳定极点 {D.p:.1f} rad/s，摆质量 {M_PEND*1e3:.0f} g。"
               f"小车运动部分按 {M_CART*1e3:.0f} g；控制 {1/TS:.0f} Hz；步进加速度上限 {A_MAX} m/s²、速度上限 {V_MAX} m/s；"
               f"软件限位 ±{X_SOFT*1e3:.0f} mm，硬限位 ±{X_HARD*1e3:.0f} mm；转轴摩擦 {TAU_F*1e3} mN·m；AS5600 量化。")
    out.append("")
    for m in ("B", "C"):
        K, r = gains(m)
        names = ["θ (rad)", "θ' (rad/s)", "x (m)", "x' (m/s)", "ω (rad/s)"][: K.shape[1]]
        out.append(f"**模式 {m} 的 LQR 增益**（u = −K·s，闭环离散极点最大模 {r:.3f}）：")
        out.append("")
        out.append("| 输入 | " + " | ".join(names) + " |")
        out.append("|---" * (len(names) + 1) + "|")
        labels = ["小车加速度 u (m/s²)", "飞轮电压 U (V)"]
        for i in range(K.shape[0]):
            out.append(f"| {labels[i]} | " + " | ".join(f"{k:.4g}" for k in K[i]) + " |")
        out.append("")
    out.append("## 起摆 + 接住（从自然下垂静止开始，8 s）")
    out.append("")
    out.append("| 模式 | 起摆加速度 m/s² | 结果 | 到顶时间 s | 小车最远 mm | 最高速度 m/s | 最大加速度 m/s² | 皮带最大拉力 N | 最后 1 s 倾角 RMS ° |")
    out.append("|---|---|---|---|---|---|---|---|---|")
    for m in ("B", "C"):
        for asw in (3.0, 5.0, 8.0):
            r = simulate(m, a_swing=asw)
            out.append(f"| {m} | {asw} | {r.why} | {r.t_catch:.2f} | {r.x_peak*1e3:.0f} | {r.v_peak:.2f} | {r.a_peak:.1f} | {r.f_peak:.1f} | {r.rms_deg:.2f} |")
    out.append("")
    out.append("## 平衡时抗推（竖直平衡 2 s 后给摆一个角速度冲击）")
    out.append("")
    out.append("| 模式 | 冲击 °/s | 结果 | 小车最远 mm | 最大加速度 m/s² | 皮带最大拉力 N |")
    out.append("|---|---|---|---|---|---|")
    for m in ("B", "C"):
        for p in (30, 60, 100):
            r = simulate(m, start_deg=0.0, push_at=2.0, push_dps=p, t_max=5.0)
            out.append(f"| {m} | {p} | {r.why} | {r.x_peak*1e3:.0f} | {r.a_peak:.1f} | {r.f_peak:.1f} |")
    out.append("")
    t_avail = 0.15  # N·m，17HS4401 在 24 V、约 1500 rpm 时的大致可用扭矩（矩频曲线常见值，偏保守）
    out.append(f"**步进电机余量：** 42 步进（40 mm 机身）在 24 V、约 1500 rpm（1 m/s）时可用扭矩按 {t_avail} N·m 估，"
               f"换成皮带力约 {t_avail/PULLEY_R:.0f} N；低速时 0.4 N·m 约 {0.4/PULLEY_R:.0f} N。和上表的最大拉力比较。")
    Path(__file__).with_name("cart_results.md").write_text("\n".join(out) + "\n", encoding="utf-8")
    print("\n".join(out))


if __name__ == "__main__":
    main()
