"""
反作用轮倒立摆 —— 尺寸计算 + 非线性仿真（只用 Python 标准库）

运行:  python pendulum_sizing.py
输出:  同目录下的 sizing_results.md（规格文档 Redesign_Spec.md 引用这里的数字）

所有输入参数都在 "参数" 一节。标了 (A) 的是假设值，需要用 Redesign_Spec.md 第 7 节的
验证测试替换成实测值后重新运行。

模型（平面，θ 从竖直向上量，向倾倒方向为正）：
    J_p * θ'' = m·g·l·sinθ − τ_m − τ_f·sgn(θ')
    I_w * (θ'' + ω') = τ_m                      ω = 飞轮相对摆体的转速
    τ_m = η · Kt · (U − Ke·ω) / R               电压模式 FOC，含反电动势，Ke = Kt
J_p 是除飞轮自转惯量以外、整个摆动部分对转轴的转动惯量（飞轮质量按质点放在 L 处）。
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, replace
from pathlib import Path

G = 9.81
DEG = math.pi / 180.0
AS5600_STEP_DEG = 360.0 / 4096.0

# ---------------------------------------------------------------------------
# 参数
# ---------------------------------------------------------------------------

RHO_RESIN = 1200.0  # kg/m^3 (A) SLA 树脂 / PLA 量级；CAD 里没设材料，默认 1000
CAD_DENSITY = 1000.0  # SolidWorks 未设材料时的默认密度

# SolidWorks 读出的值（2026-11-15，密度 1000）
CAD_WHEEL_MASS = 0.16007  # kg   飞轮.STEP / 连轴器.SLDPRT，Ø150 x 15 mm
CAD_WHEEL_ISPIN = 5.4946e-4  # kg m^2 绕自转轴
CAD_ARM_MASS = 0.020294  # kg   臂.SLDPRT
CAD_ARM_COM_FROM_PIVOT = 0.056  # m
CAD_PIVOT_PARTS_MASS = 0.0014011 + 0.0015739  # 内衬套 + 盖片
CAD_L_WHEEL = 0.120  # m    整体1.SLDASM 中飞轮中心到转轴中心（平面内）
CAD_WHEEL_OVERHANG = 0.031  # m 臂端质量（飞轮+电机）质心到臂端板中面的轴向距离。电机装在臂外侧、飞轮朝外（2026-11-16 用户确认，SolidWorks 复查）

MOTOR_MASS = 0.040  # kg (A) 2208 云台电机，需称重
TIP_ELECTRONICS_MASS = 0.008  # kg (A) 电机端 AS5600 板 + 磁铁 + 螺丝


@dataclass(frozen=True)
class Design:
    name: str
    m_wheel: float  # kg
    I_w: float  # kg m^2，飞轮 + 转子外壳 绕自转轴
    m_tip: float  # kg，L 处除飞轮外的质量（电机、编码器板）
    L: float  # m，飞轮/电机中心到转轴
    m_arm: float  # kg
    arm_com: float  # m
    arm_len: float  # m（用于 J 估算，按细杆）
    m_pivot: float = 0.0  # kg，转轴处转动件（质心在转轴上）
    m_cw: float = 0.0  # kg，转轴下方的配重
    l_cw: float = 0.0  # m，配重在转轴下方的距离
    overhang: float = 0.0  # m，飞轮质量平面到臂/轴承中面的轴向偏置
    # 电机
    KV: float = 100.0  # rpm/V
    R: float = 8.25  # ohm（厂家值，按线-线理解）
    torque_eff: float = 1.0  # 实测扭矩 / 名义扭矩
    U_limit: float = 2.5  # V，平衡时电压上限
    # 转轴
    tau_f: float = 0.0  # N m，库仑摩擦

    @property
    def Kt(self) -> float:
        return 60.0 / (2.0 * math.pi * self.KV)  # N m/A，同时作 Ke (V s/rad)

    @property
    def a(self) -> float:  # 扭矩 / 电压
        return self.torque_eff * self.Kt / self.R

    @property
    def sum_ml(self) -> float:
        return (self.m_wheel + self.m_tip) * self.L + self.m_arm * self.arm_com - self.m_cw * self.l_cw

    @property
    def mgl(self) -> float:  # N m / rad（小角度重力刚度）
        return G * self.sum_ml

    @property
    def J_p(self) -> float:
        return ((self.m_wheel + self.m_tip) * self.L ** 2
                + self.m_arm * self.arm_len ** 2 / 3.0
                + self.m_cw * self.l_cw ** 2)

    @property
    def p(self) -> float:  # 不稳定极点 rad/s
        return math.sqrt(self.mgl / self.J_p)

    @property
    def m_rot(self) -> float:
        return self.m_wheel + self.m_tip + self.m_arm + self.m_pivot + self.m_cw


# --- 现状（暑假版），按 CAD + 树脂密度 -------------------------------------
s = RHO_RESIN / CAD_DENSITY
CURRENT_HEAVY = Design(
    name="现状-原飞轮",
    m_wheel=CAD_WHEEL_MASS * s,
    I_w=CAD_WHEEL_ISPIN * s,
    m_tip=MOTOR_MASS + TIP_ELECTRONICS_MASS,
    L=CAD_L_WHEEL,
    m_arm=CAD_ARM_MASS * s,
    arm_com=CAD_ARM_COM_FROM_PIVOT,
    arm_len=0.13,
    m_pivot=CAD_PIVOT_PARTS_MASS * s,
    overhang=CAD_WHEEL_OVERHANG,
    U_limit=2.5,
)
# 7/16 之后飞轮被减重，没有数据 —— 假设质量和惯量都减半 (A)
CURRENT_LIGHT = replace(CURRENT_HEAVY, name="现状-减重飞轮(A)",
                        m_wheel=CURRENT_HEAVY.m_wheel * 0.5, I_w=CURRENT_HEAVY.I_w * 0.5)

# --- V2（本次实际要做的）：底座/臂/盖片/单轴承不变，只换轴套和飞轮 ----------------
# 数值来自 02_CAD/v2 的 SolidWorks 模型（2026-11-16，轮缘加了 6 个 M4 配重孔、不装配重）：
# 飞轮_v2 体积 52.63 cm³，绕自转轴惯量 1.3496e-4 kg·m²（密度 1000 时），按树脂 1.2 换算；L 仍是 120 mm。
V2_WHEEL_VOL = 52.63e-6
V2_WHEEL_ISPIN_RHO1000 = 1.3496e-4
V2 = Design(
    name="V2 新轴套+新飞轮",
    m_wheel=V2_WHEEL_VOL * RHO_RESIN,
    I_w=V2_WHEEL_ISPIN_RHO1000 * s + 0.015 * 0.013 ** 2,
    m_tip=MOTOR_MASS + TIP_ELECTRONICS_MASS,
    L=CAD_L_WHEEL,
    m_arm=CAD_ARM_MASS * s,
    arm_com=CAD_ARM_COM_FROM_PIVOT,
    arm_len=0.13,
    m_pivot=(5.376e-6 + 0.133e-6 + 1.305e-6) * RHO_RESIN + 0.001,  # 轴套+隔圈+压盖+M3 螺钉
    overhang=0.0214,  # 臂端质量（飞轮+电机）质心到臂端板中面，电机在臂外侧
    U_limit=6.0,
    tau_f=0.0015,
)

# --- V3（2026-11-16 定的转轴方案 B）：Ø8 钢轴 + 2×688ZZ（跨距 30）+ 2020 型材 + 新摆臂 ----------------
# 数值来自 02_CAD/v3 的 SolidWorks 模型（整体_v3.SLDASM，竖直姿态，树脂 1.2、钢 7.85；电机 40 g (A)）。
# 飞轮沿用 飞轮_v2（63.2 g）。L 仍是 120 mm。
V3_WHEEL_MASS = 0.06316          # 飞轮_v2 × 1.2
V3_WHEEL_ISPIN = 1.620e-4        # 飞轮_v2 绕自转轴，× 1.2
V3_TIP_MASS = MOTOR_MASS + 0.003 + 0.004 + 0.0006  # 电机 + 电机 AS5600 板 + 4×M3×12 + 3×M2（A）
V3_ARM_MASS = 0.02806 + 0.0013 + 0.004              # 摆臂_v3 + 夹紧 M3 螺钉螺母 + 臂上的线 (A)
V3_ARM_COM = (0.02806 * 0.0640 + 0.0013 * -0.014 + 0.004 * 0.060) / V3_ARM_MASS
V3_ARM_J = (8.193e-5 + 0.02806 * 0.0640 ** 2) + 0.0013 * 0.014 ** 2 + 0.004 * 0.060 ** 2  # 对转轴
V3_PIVOT_MASS = 0.0256 + 2 * 0.00149 + 0.01407 + 0.00123 + 0.00053 + 0.00024 + 0.00003  # 轴、内圈、轴环、磁铁帽、磁铁、垫圈
# 臂端质量（电机+飞轮+板+螺钉）质心 Z = 26.5 mm；臂 U 形槽截面中性面 Z ≈ 3.2 mm
V3 = Design(
    name="V3 Ø8 轴 + 2×688",
    m_wheel=V3_WHEEL_MASS,
    I_w=V3_WHEEL_ISPIN + 0.015 * 0.013 ** 2,
    m_tip=V3_TIP_MASS,
    L=0.120,
    m_arm=V3_ARM_MASS,
    arm_com=V3_ARM_COM,
    arm_len=math.sqrt(3 * V3_ARM_J / V3_ARM_MASS),  # 让 m·len²/3 等于 CAD 算出的臂惯量
    m_pivot=V3_PIVOT_MASS,
    overhang=0.0233,
    U_limit=6.0,
    tau_f=0.0015,
)
# 臂截面：16 × 8 mm，中段外侧开 9 × 5 mm 走线槽（U 形），出平面惯性矩 433 mm⁴，等效矩形宽 = 12·I/t³
V3_ARM_I = 433e-12
V3_ARM_B_EQ = 12 * V3_ARM_I / 0.008 ** 3

# --- 重新设计 R1（备选，没采用）：两个 688 轴承 + 短臂 ------------------------------
# 碗形印刷飞轮包住电机外壳（偏置降到 ~18 mm），Ø120 外径，轮缘平均半径 55 mm。
# 基线用 50 g 印刷轮缘；第 6 节扫描显示更重的轮缘（钢圈）反而更差，见 Redesign_Spec.md。
R1_RING_MASS = 0.050
R1_RING_RADIUS = 0.055
R1_HUB_MASS = 0.012


def r1_design(L=0.10, ring_mass=R1_RING_MASS, ring_r=R1_RING_RADIUS, **kw) -> Design:
    I_ring = ring_mass * ring_r ** 2
    I_hub = R1_HUB_MASS * 0.03 ** 2 / 2
    I_rotor = 0.015 * 0.013 ** 2  # 2208 外转子壳 (A)
    base = dict(
        name=f"R1 L={L*1000:.0f}mm 圈{ring_mass*1000:.0f}g",
        m_wheel=ring_mass + R1_HUB_MASS,
        I_w=I_ring + I_hub + I_rotor,
        m_tip=MOTOR_MASS + TIP_ELECTRONICS_MASS,
        L=L,
        m_arm=0.030,
        arm_com=L / 2,
        arm_len=L,
        m_pivot=0.010,  # Ø8 轴 + 夹紧环 + 磁铁座
        overhang=0.018,
        U_limit=6.0,
        tau_f=0.0015,
    )
    base.update(kw)
    return Design(**base)


R1 = r1_design()

# ---------------------------------------------------------------------------
# 静态计算
# ---------------------------------------------------------------------------


def hold_angle_deg(d: Design, U: float) -> float:
    """在电压 U 下静止堵转扭矩能顶住的最大倾角（忽略摩擦）。"""
    r = d.a * U / d.mgl
    return 90.0 if r >= 1 else math.asin(r) / DEG


def kp_min_v_per_deg(d: Design) -> float:
    """纯比例控制要抵得过重力刚度所需的最小 KP（V/deg），实际要取 ~2 倍。"""
    return d.mgl / d.a * DEG


def swing_cycles(mgl: float, tau_f: float, start_deg=45.0, stop_deg=3.0) -> float:
    """下垂摆在库仑摩擦下，从 start 摆到幅值 < stop 的完整周期数（能量法）。"""
    th = start_deg * DEG
    half = 0
    while th > stop_deg * DEG and half < 10000:
        lo, hi = 0.0, th
        # 解 mgl(cos t - cos th) = tau_f (th + t)
        for _ in range(60):
            mid = (lo + hi) / 2
            f = mgl * (math.cos(mid) - math.cos(th)) - tau_f * (th + mid)
            if f > 0:
                lo = mid
            else:
                hi = mid
        th = lo
        half += 1
        if th < 1e-6:
            break
    return half / 2.0


def friction_from_cycles(mgl: float, cycles: float) -> float:
    lo, hi = 1e-6, 0.2
    for _ in range(60):
        mid = math.sqrt(lo * hi)
        if swing_cycles(mgl, mid) > cycles:
            lo = mid
        else:
            hi = mid
    return math.sqrt(lo * hi)


def kick_peak_deg(d: Design, U: float, t_pulse: float, tau_f: float) -> float:
    """下垂时给一个电压脉冲，摆体的最大偏角（理论扭矩 × torque_eff）。"""
    dt = 1e-4
    ph = phd = w = 0.0
    peak = 0.0
    t = 0.0
    while t < t_pulse + 1.0:
        u = U if t < t_pulse else 0.0
        tau = d.a * (u - d.Kt * w)
        drive = -d.mgl * math.sin(ph) - tau
        if abs(phd) < 1e-4 and abs(drive) <= tau_f:
            phdd = 0.0
            phd = 0.0
        else:
            phdd = (drive - tau_f * math.copysign(1.0, phd if phd != 0 else drive)) / d.J_p
        wdd = tau / d.I_w - phdd
        phd += phdd * dt
        ph += phd * dt
        w += wdd * dt
        peak = max(peak, abs(ph))
        t += dt
    return peak / DEG


def out_of_plane(d: Design, E: float, b: float, t: float) -> tuple[float, float, float]:
    """悬伸质量产生的出平面弯矩，以及矩形截面臂的端部转角(deg)和挠度(mm)。"""
    M = (d.m_wheel + d.m_tip) * G * d.overhang
    I = b * t ** 3 / 12.0
    slope = M * d.L / (E * I)
    defl = M * d.L ** 2 / (2 * E * I)
    return M, slope / DEG, defl * 1000


# ---------------------------------------------------------------------------
# 控制器：线性化 + Ackermann 极点配置
# ---------------------------------------------------------------------------


def matmul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(len(B))) for j in range(len(B[0]))] for i in range(len(A))]


def matvec(A, v):
    return [sum(A[i][k] * v[k] for k in range(len(v))) for i in range(len(A))]


def inv3(M):
    a, b, c = M[0]
    d, e, f = M[1]
    g, h, i = M[2]
    det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    if abs(det) < 1e-30:
        raise ValueError("不可控")
    return [[(e * i - f * h) / det, (c * h - b * i) / det, (b * f - c * e) / det],
            [(f * g - d * i) / det, (a * i - c * g) / det, (c * d - a * f) / det],
            [(d * h - e * g) / det, (b * g - a * h) / det, (a * e - b * d) / det]]


def linear_model(d: Design):
    J, Iw, a, c = d.J_p, d.I_w, d.a, d.a * d.Kt
    k = d.mgl / J
    A = [[0, 1, 0], [k, 0, c / J], [-k, 0, -c * (1 / Iw + 1 / J)]]
    B = [0, -a / J, a * (1 / Iw + 1 / J)]
    return A, B


def place_poles(d: Design, factors=(2.0, 1.5, 0.3)) -> tuple[float, float, float]:
    """返回固件单位的增益 (KP V/deg, KD V/(deg/s), KW V/(rad/s))，约定 U>0 把 θ>0 推回。"""
    A, B = linear_model(d)
    lam = [-f * d.p for f in factors]
    # (s-l1)(s-l2)(s-l3) = s^3 + a2 s^2 + a1 s + a0
    a2 = -(lam[0] + lam[1] + lam[2])
    a1 = lam[0] * lam[1] + lam[0] * lam[2] + lam[1] * lam[2]
    a0 = -lam[0] * lam[1] * lam[2]
    AB = matvec(A, B)
    AAB = matvec(A, AB)
    Wc = [[B[i], AB[i], AAB[i]] for i in range(3)]
    A2 = matmul(A, A)
    A3 = matmul(A2, A)
    I3 = [[1 if i == j else 0 for j in range(3)] for i in range(3)]
    Phi = [[A3[i][j] + a2 * A2[i][j] + a1 * A[i][j] + a0 * I3[i][j] for j in range(3)] for i in range(3)]
    Wi = inv3(Wc)
    row = Wi[2]
    K = [sum(row[k] * Phi[k][j] for k in range(3)) for j in range(3)]
    # U = -K x  ->  固件形式 U = KP*θdeg + KD*rate_dps + KW*ω
    return (-K[0] * DEG, -K[1] * DEG, -K[2])


# ---------------------------------------------------------------------------
# 非线性仿真
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class Ctrl:
    kp: float  # V/deg
    kd: float  # V/(deg/s)
    kw: float  # V/(rad/s)
    hz: float = 200.0
    rate_source: str = "enc"  # "enc" = AS5600 差分 + 现有一阶滤波; "gyro" = 陀螺仪
    gyro_noise_dps: float = 0.1
    label: str = ""


@dataclass
class SimResult:
    ok: bool
    fell_at: float | None
    max_theta: float
    max_wheel: float
    max_U: float
    rms_power: float
    final_rms_theta: float


def simulate(d: Design, c: Ctrl, theta0_deg: float, T=3.0, dt=2e-4, zero_err_deg=0.0, seed=1) -> SimResult:
    rng = random.Random(seed)
    th, thd, w = theta0_deg * DEG, 0.0, 0.0
    Ts = 1.0 / c.hz
    t_next = 0.0
    U = 0.0
    prev_meas = None
    rate_est = 0.0
    w_est = 0.0
    alpha_w = Ts / (0.01 + Ts)
    Kt, a, J, Iw, mgl, tf = d.Kt, d.a, d.J_p, d.I_w, d.mgl, d.tau_f
    max_th = max_w = max_u = 0.0
    e_sum = 0.0
    tail = []
    t = 0.0

    def f(th, thd, w, U):
        tau = a * (U - Kt * w)
        fric = tf * math.tanh(thd / 0.01)
        thdd = (mgl * math.sin(th) - tau - fric) / J
        wdd = tau / Iw - thdd
        return thd, thdd, wdd

    while t < T:
        if t >= t_next - 1e-12:
            meas = round((th / DEG + zero_err_deg) / AS5600_STEP_DEG) * AS5600_STEP_DEG
            if c.rate_source == "gyro":
                rate_est = thd / DEG + rng.gauss(0.0, c.gyro_noise_dps)
            else:
                if prev_meas is not None:
                    rate_est += 0.22 * ((meas - prev_meas) / Ts - rate_est)
            prev_meas = meas
            w_est += alpha_w * (w - w_est)
            U = c.kp * meas + c.kd * rate_est + c.kw * w_est
            U = max(-d.U_limit, min(d.U_limit, U))
            t_next += Ts
        k1 = f(th, thd, w, U)
        k2 = f(th + dt / 2 * k1[0], thd + dt / 2 * k1[1], w + dt / 2 * k1[2], U)
        k3 = f(th + dt / 2 * k2[0], thd + dt / 2 * k2[1], w + dt / 2 * k2[2], U)
        k4 = f(th + dt * k3[0], thd + dt * k3[1], w + dt * k3[2], U)
        th += dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        thd += dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        w += dt / 6 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])
        t += dt
        I = (U - Kt * w) / d.R
        e_sum += I * I * d.R * dt
        max_th = max(max_th, abs(th) / DEG)
        max_w = max(max_w, abs(w))
        max_u = max(max_u, abs(U))
        if t > T - 1.0:
            tail.append(th / DEG)
        if abs(th) > 25 * DEG or abs(w) > 90.0:
            return SimResult(False, t, max_th, max_w, max_u, math.sqrt(e_sum / t), float("nan"))
    rms_tail = math.sqrt(sum(x * x for x in tail) / len(tail))
    return SimResult(rms_tail < 1.0, None, max_th, max_w, max_u, math.sqrt(e_sum / T), rms_tail)


def max_recoverable(d: Design, c: Ctrl, **kw) -> float:
    """能救回来的最大初始倾角（静止释放），二分搜索，单位 deg。"""
    if not simulate(d, c, 0.5, **kw).ok:
        return 0.0
    lo, hi = 0.5, 25.0
    if simulate(d, c, hi, **kw).ok:
        return hi
    for _ in range(9):
        mid = (lo + hi) / 2
        if simulate(d, c, mid, **kw).ok:
            lo = mid
        else:
            hi = mid
    return lo


def best_gains(d: Design, rate_source="gyro", hz=500.0, theta_test=5.0):
    """在几组候选极点里挑能救回最大初始角的一组。"""
    candidates = [(2.0, 1.5, 0.3), (2.5, 2.0, 0.3), (1.6, 1.3, 0.25), (3.0, 2.0, 0.4), (2.0, 1.5, 0.15)]
    best = None
    for fac in candidates:
        kp, kd, kw = place_poles(d, fac)
        c = Ctrl(kp, kd, kw, hz=hz, rate_source=rate_source, label=f"极点 {fac}")
        m = max_recoverable(d, c)
        if best is None or m > best[0]:
            best = (m, c, fac)
    return best


# ---------------------------------------------------------------------------
# 报告
# ---------------------------------------------------------------------------


def fmt(x, n=3):
    if x is None:
        return "—"
    if isinstance(x, str):
        return x
    if x == 0:
        return "0"
    if abs(x) >= 1000 or abs(x) < 1e-3:
        return f"{x:.{n-1}e}"
    return f"{x:.{n}g}"


def main():
    out = []
    P = out.append
    P("# 尺寸计算与仿真结果（自动生成）")
    P("")
    P("由 `pendulum_sizing.py` 生成，不要手改。参数里的假设值 (A) 实测后改脚本再跑一遍。")
    P("")
    P(f"- 树脂密度 (A) {RHO_RESIN:.0f} kg/m³；电机质量 (A) {MOTOR_MASS*1000:.0f} g；"
      f"Kt = Ke = 60/(2π·KV) = {CURRENT_HEAVY.Kt:.4f} N·m/A；R = {CURRENT_HEAVY.R} Ω")
    P("- 扭矩/电压 a = η·Kt/R。η = 实测/名义扭矩，设计计算取 1，敏感性分析里单独看 η < 1。")
    P("")

    # ---- 1. 质量特性 ----
    designs = [CURRENT_HEAVY, CURRENT_LIGHT, V2, V3, R1]
    P("## 1. 质量特性与基本动力学量")
    P("")
    P("| 量 | 单位 | " + " | ".join(d.name for d in designs) + " |")
    P("|---|---|" + "---|" * len(designs))
    rows = [
        ("飞轮质量 m_w", "g", lambda d: d.m_wheel * 1000),
        ("飞轮自转惯量 I_w", "kg·m²", lambda d: d.I_w),
        ("L 处其它质量（电机等）", "g", lambda d: d.m_tip * 1000),
        ("飞轮中心到转轴 L", "mm", lambda d: d.L * 1000),
        ("摆动部分总质量", "g", lambda d: d.m_rot * 1000),
        ("Σm·l", "kg·m", lambda d: d.sum_ml),
        ("重力刚度 m·g·l", "N·m/rad", lambda d: d.mgl),
        ("对转轴惯量 J_p（不含 I_w）", "kg·m²", lambda d: d.J_p),
        ("不稳定极点 p = √(mgl/J_p)", "rad/s", lambda d: d.p),
        ("误差翻倍时间 ln2/p", "ms", lambda d: math.log(2) / d.p * 1000),
        ("扭矩/电压 a", "mN·m/V", lambda d: d.a * 1000),
        ("平衡电压上限", "V", lambda d: d.U_limit),
        ("上限时堵转扭矩", "mN·m", lambda d: d.a * d.U_limit * 1000),
        ("上限电压能静止顶住的倾角", "°", lambda d: hold_angle_deg(d, d.U_limit)),
        ("12 V 能静止顶住的倾角", "°", lambda d: hold_angle_deg(d, 12.0)),
        ("纯 P 控制最小 KP（实际取 ≥2 倍）", "V/°", kp_min_v_per_deg),
        ("反电动势吃掉全部上限电压时的轮速", "rad/s", lambda d: d.U_limit / d.Kt),
    ]
    for label, unit, fn in rows:
        P(f"| {label} | {unit} | " + " | ".join(fmt(fn(d)) for d in designs) + " |")
    P("")
    P("暑假固件：KP 默认 0.04、上限 0.15 V/°；KD 默认 0.003、上限 0.02 V/(°/s)。和上表的最小 KP 对比。")
    P("")

    # ---- 2. 摩擦 ----
    P("## 2. 转轴摩擦（由自由摆动衰减反推）")
    P("")
    P("记录是“从约 45° 放手，能看到约 4 次摆动”。“一次”是指完整周期还是半个摆动不确定，两种都算。"
      "库仑摩擦下每半次摆动的幅值损失由能量法求：mgl(cosθₙ₊₁ − cosθₙ) = τ_f(θₙ + θₙ₊₁)。")
    P("")
    P("| 解释 | 估计摩擦 τ_f (mN·m) | 占 2.5 V 名义扭矩 | 占 6 V 名义扭矩 |")
    P("|---|---|---|---|")
    d = CURRENT_HEAVY
    for label, cyc in [("4 个完整周期", 4.0), ("4 个半摆（2 周期）", 2.0)]:
        tf = friction_from_cycles(d.mgl, cyc)
        P(f"| {label} | {tf*1000:.1f} | {tf/(d.a*2.5)*100:.0f}% | {tf/(d.a*6)*100:.0f}% |")
    P("")
    P("| 目标摩擦 τ_f (mN·m) | 同一结构下能摆的周期数（45°→3°） | V3 结构下周期数 | R1 结构下周期数 |")
    P("|---|---|---|---|")
    for tf in (0.5e-3, 1.0e-3, 1.5e-3, 3e-3):
        P(f"| {tf*1000:.1f} | {swing_cycles(CURRENT_HEAVY.mgl, tf):.0f} | {swing_cycles(V3.mgl, tf):.0f} | {swing_cycles(R1.mgl, tf):.0f} |")
    P("")
    tf_cur = friction_from_cycles(CURRENT_HEAVY.mgl, 4.0)

    # ---- 3. KICK 数据反推实际扭矩 ----
    P("## 3. 用 7 月 KICK 数据反推电机实际扭矩")
    P("")
    P("轮速很低（≤ 3 rad/s，反电动势 < 0.3 V），所以 τ ≈ I_w·α。减重后飞轮的 I_w 不知道，取两个边界："
      "原飞轮（上界）和减半（假设）。")
    P("")
    P("| 电压 | 脉宽 | 末速度 | 平均角加速度 | 名义扭矩 | 实际扭矩（I_w=原飞轮） | 实际扭矩（I_w=一半） | 实际/名义 |")
    P("|---|---|---|---|---|---|---|---|")
    kicks = [(2.5, 0.3, 2.28), (4.0, 0.2, 3.17), (6.0, 0.15, 2.30)]
    for U, tp, wend in kicks:
        alpha = wend / tp
        nom = CURRENT_HEAVY.a * U
        hi = CURRENT_HEAVY.I_w * alpha
        lo = CURRENT_LIGHT.I_w * alpha
        P(f"| {U} V | {tp*1000:.0f} ms | {wend} rad/s | {alpha:.1f} rad/s² | {nom*1000:.1f} mN·m | "
          f"{hi*1000:.1f} mN·m | {lo*1000:.1f} mN·m | {lo/nom*100:.0f}–{hi/nom*100:.0f}% |")
    P("")
    P("如果扭矩是名义值，下垂时同样的脉冲应该让摆体偏多少（无摩擦 / 有估计摩擦）。实测都是 ≤ 0.088°（一个编码器格）：")
    P("")
    P("| 脉冲 | 名义扭矩、无摩擦 | 名义扭矩、τ_f 估计值 | 实测扭矩(≈15%)、τ_f 估计值 |")
    P("|---|---|---|---|")
    for U, tp, _ in kicks:
        a_ = kick_peak_deg(CURRENT_LIGHT, U, tp, 0.0)
        b_ = kick_peak_deg(CURRENT_LIGHT, U, tp, tf_cur)
        c_ = kick_peak_deg(replace(CURRENT_LIGHT, torque_eff=0.15), U, tp, tf_cur)
        P(f"| {U} V / {tp*1000:.0f} ms | {a_:.1f}° | {b_:.2f}° | {c_:.2f}° |")
    P("")

    # ---- 4. 结构 ----
    P("## 4. 悬伸飞轮的出平面弯矩与臂的变形")
    P("")
    P("飞轮的质量平面离臂/轴承中面有轴向偏置 e，重力产生恒定的出平面弯矩 M = m·g·e（与倾角无关），"
      "单个深沟球轴承抗倾覆刚度很低，树脂臂本身也会弯。按矩形截面悬臂估算端部转角和挠度：")
    P("")
    P("| 方案 | e (mm) | M (N·m) | 臂截面 b×t (mm) | E (GPa) | 端部转角 | 端部挠度 |")
    P("|---|---|---|---|---|---|---|")
    for dd, b, t_, E in [(CURRENT_HEAVY, 20e-3, 5e-3, 2.5e9), (CURRENT_LIGHT, 20e-3, 5e-3, 2.5e9),
                         (V2, 20e-3, 5e-3, 2.5e9), (V3, V3_ARM_B_EQ, 8e-3, 2.5e9),
                         (R1, 20e-3, 8e-3, 2.5e9), (R1, 20e-3, 3e-3, 69e9)]:
        M, sl, de = out_of_plane(dd, E, b, t_)
        P(f"| {dd.name} | {dd.overhang*1000:.0f} | {M:.3f} | {b*1000:.0f}×{t_*1000:.0f} | {E/1e9:.1f} | {sl:.2f}° | {de:.2f} mm |")
    P("")
    P(f"V3 的臂是 16 × 8 mm、外侧开走线槽的 U 形截面（I = 433 mm⁴），表里按等效矩形 {V3_ARM_B_EQ*1000:.1f} × 8 mm 计算，"
      "用整根 120 mm 都是 U 形截面来估，偏保守。V3 的倾覆力矩由两个 688 轴承以力偶承担（跨距 30 mm），"
      "不再压歪单个轴承。")
    P("")
    W3 = (V3.m_rot) * G
    zc = 9.88e-3  # CAD：转动部分质心 Z（以臂毂内端面为 0，向外为正）
    R_out = W3 * (zc + 0.033) / 0.030
    R_in = W3 - R_out
    mu, dm = 0.0015, 0.012
    tf_load = mu * (abs(R_out) + abs(R_in)) * dm / 2
    tf_pre = mu * 10.0 * dm / 2  # 波形垫圈预紧按 10 N (A)
    P(f"V3 轴承静载（只有重力）：外侧（Z = −3）{R_out:.2f} N，内侧（Z = −33）{R_in:.2f} N（方向相反）。"
      f"按 μ = {mu} 和平均直径 {dm*1000:.0f} mm 估算摩擦力矩：径向载荷 {tf_load*1000:.3f} mN·m，"
      f"波形垫圈 10 N 预紧 {tf_pre*1000:.3f} mN·m。ZZ 防尘盖是非接触的，加上油脂搅动，两个轴承合计估计 < 0.3 mN·m，"
      "远小于 S4 的 1.5 mN·m。剩下的摩擦主要来自线束，用 V4 实测。")
    P("")
    P("现状的臂厚 5 mm 是用 CAD 体积 / 投影面积估出来的 (A)。最后一行是 3 mm 铝板（6061）。"
      "树脂在持续载荷下还会蠕变，实际会比这个更差。")
    P("")

    # ---- 5. 仿真 ----
    P("## 5. 非线性仿真：能不能立住")
    P("")
    P("仿真包含：电压饱和、反电动势、转轴库仑摩擦、AS5600 0.088° 量化、控制周期零阶保持、"
      "现有固件的角速度滤波（差分 + 0.22 一阶）或陀螺仪（噪声 0.1 °/s）、电机编码器速度滤波 Tf=10 ms。"
      "摩擦用 τ_f·tanh(θ'/0.01) 平滑近似，会低估真实的静摩擦卡滞。"
      "判据：3 s 内倾角不超过 25°、轮速不超过 90 rad/s，并且最后 1 s 倾角 RMS < 1°。"
      "“最大可救初始角” = 从静止释放时还能救回来的最大倾角。")
    P("")
    P("| 工况 | 结构 | 电压上限 | τ_f (mN·m) | η | 角速度来源 / 频率 | KP V/° | KD V/(°/s) | KW V/(rad/s) | 3° 释放 | 最大可救初始角 |")
    P("|---|---|---|---|---|---|---|---|---|---|---|")

    def row(tag, d, c):
        r3 = simulate(d, c, 3.0)
        mr = max_recoverable(d, c)
        # 无控制（U=0）时单靠摩擦“撑住”的角度，作为基线，防止把摩擦误当成平衡
        base = max_recoverable(d, Ctrl(0.0, 0.0, 0.0, hz=c.hz, rate_source=c.rate_source))
        if r3.ok:
            status = "立住"
        elif r3.fell_at:
            status = f"{r3.fell_at:.2f} s 倒"
        else:
            status = f"不倒但停不下：±{r3.max_theta:.1f}° 极限环"
        if mr <= base + 0.3:
            mtxt = f"无（{mr:.1f}° 内是摩擦撑住，不加控制也一样）" if mr > 0 else "无"
        else:
            mtxt = f"{mr:.1f}°"
        P(f"| {tag} | {d.name} | {d.U_limit} V | {d.tau_f*1000:.1f} | {d.torque_eff:g} | {c.rate_source} / {c.hz:.0f} Hz | "
          f"{c.kp:.3f} | {c.kd:.4f} | {c.kw:.4f} | {status} | {mtxt} |")
        return r3, mr

    cur_f = replace(CURRENT_LIGHT, tau_f=tf_cur)
    # 暑假固件参数（两种 KW 符号取好的那个）
    for tag, kp, kd, kw in [("A 暑假默认增益", 0.04, 0.003, 0.004), ("B 暑假允许的最大增益", 0.15, 0.02, 0.03)]:
        best = None
        for sgn in (1, -1):
            c = Ctrl(kp, kd, sgn * kw, hz=200, rate_source="enc")
            mr = max_recoverable(cur_f, c)
            if best is None or mr > best[0]:
                best = (mr, c)
        row(tag, cur_f, best[1])

    # 现状结构 + 按模型算的增益
    g_cur = best_gains(replace(cur_f, U_limit=2.5), rate_source="enc", hz=200)
    row("C 现状结构 + 模型增益 + 2.5 V", replace(cur_f, U_limit=2.5), g_cur[1])
    cur6 = replace(cur_f, U_limit=6.0)
    g_cur6 = best_gains(cur6, rate_source="gyro", hz=500)
    row("D 现状结构 + 模型增益 + 6 V + 陀螺仪", cur6, g_cur6[1])
    row("E 同 D，但摩擦降到 1.5 mN·m", replace(cur6, tau_f=0.0015), g_cur6[1])
    row("F 同 E，扭矩只有名义的 15%", replace(cur6, tau_f=0.0015, torque_eff=0.15),
        best_gains(replace(cur6, tau_f=0.0015, torque_eff=0.15))[1])

    g_v2 = best_gains(V2, rate_source="gyro", hz=500)
    row("V2-a 本次方案 + 6 V + 陀螺仪 500 Hz", V2, g_v2[1])
    g_v2_enc = best_gains(V2, rate_source="enc", hz=200)
    row("V2-b 同上，编码器差分 200 Hz（现有固件结构）", V2, g_v2_enc[1])
    v2_25 = replace(V2, U_limit=2.5)
    row("V2-c 电压上限仍 2.5 V", v2_25, best_gains(v2_25)[1])
    v2_half = replace(V2, torque_eff=0.5)
    row("V2-d 扭矩只有名义的 50%", v2_half, best_gains(v2_half)[1])
    v2_15 = replace(V2, torque_eff=0.15)
    row("V2-e 扭矩只有名义的 15%（暑假实测水平）", v2_15, best_gains(v2_15)[1])
    v2_f3 = replace(V2, tau_f=0.003)
    row("V2-f 摩擦 3 mN·m", v2_f3, best_gains(v2_f3)[1])
    v2_fric = replace(V2, tau_f=tf_cur)
    row("V2-g 摩擦仍是现状水平", v2_fric, best_gains(v2_fric)[1])

    g_v3 = best_gains(V3, rate_source="gyro", hz=500)
    row("V3-a 新转轴 + 6 V + 陀螺仪 500 Hz", V3, g_v3[1])
    g_v3_enc = best_gains(V3, rate_source="enc", hz=200)
    row("V3-b 同上，编码器差分 200 Hz", V3, g_v3_enc[1])
    v3_half = replace(V3, torque_eff=0.5)
    row("V3-d 扭矩只有名义的 50%", v3_half, best_gains(v3_half)[1])
    v3_15 = replace(V3, torque_eff=0.15)
    row("V3-e 扭矩只有名义的 15%", v3_15, best_gains(v3_15)[1])
    v3_f05 = replace(V3, tau_f=0.0005)
    row("V3-h 摩擦 0.5 mN·m（S4 Should）", v3_f05, best_gains(v3_f05)[1])

    g_r1 = best_gains(R1, rate_source="gyro", hz=500)
    row("G R1 + 陀螺仪 500 Hz", R1, g_r1[1])
    g_r1_enc = best_gains(R1, rate_source="enc", hz=200)
    row("H R1 但仍用编码器差分 200 Hz", R1, g_r1_enc[1])
    row("I R1，电压上限 2.5 V", replace(R1, U_limit=2.5), best_gains(replace(R1, U_limit=2.5))[1])
    r1_half = replace(R1, torque_eff=0.5)
    row("J R1，扭矩只有名义的 50%", r1_half, best_gains(r1_half)[1])
    r1_fric = replace(R1, tau_f=tf_cur)
    row("K R1，摩擦仍是现状水平", r1_fric, best_gains(r1_fric)[1])
    P("")
    P(f"R1 选定的极点倍数（× p）：{g_r1[2]}。增益约定：U > 0 时把 θ > 0 的摆推回来；"
      "KW 的符号是相对 KP 而言的，固件里要和 SIGN 一起确认。")
    P("")
    rv = simulate(V2, g_v2[1], 5.0)
    P(f"V2 增益（极点倍数 {g_v2[2]}）：KP {g_v2[1].kp:.3f} V/°，KD {g_v2[1].kd:.4f} V/(°/s)，KW {g_v2[1].kw:.4f} V/(rad/s)。"
      f"从 5° 释放：最大轮速 {rv.max_wheel:.1f} rad/s，最大电压 {rv.max_U:.2f} V，铜耗 {rv.rms_power:.2f} W，"
      f"最后 1 s 倾角 RMS {rv.final_rms_theta:.3f}°。")
    P("")
    rv3 = simulate(V3, g_v3[1], 5.0)
    P(f"V3 增益（极点倍数 {g_v3[2]}）：KP {g_v3[1].kp:.3f} V/°，KD {g_v3[1].kd:.4f} V/(°/s)，KW {g_v3[1].kw:.4f} V/(rad/s)。"
      f"从 5° 释放：最大轮速 {rv3.max_wheel:.1f} rad/s，最大电压 {rv3.max_U:.2f} V，铜耗 {rv3.rms_power:.2f} W，"
      f"最后 1 s 倾角 RMS {rv3.final_rms_theta:.3f}°。")
    P("")
    r = simulate(R1, g_r1[1], 5.0)
    P(f"R1 从 5° 释放：最大轮速 {r.max_wheel:.1f} rad/s，最大电压 {r.max_U:.2f} V，"
      f"3 s 内铜耗等效功率 {r.rms_power:.2f} W，最后 1 s 倾角 RMS {r.final_rms_theta:.3f}°。")
    rz = simulate(R1, g_r1[1], 2.0, zero_err_deg=1.0, T=5.0)
    P(f"R1 零点标定差 1°（2° 释放，5 s）：{'立住' if rz.ok else '失败'}，最大轮速 {rz.max_wheel:.1f} rad/s —— "
      "零点误差会变成飞轮持续转动，不会直接倒。")
    P("")

    # ---- 6. 设计扫描 ----
    P("## 6. R1 设计空间扫描（2208 电机，6 V，陀螺仪 500 Hz，τ_f = 1.5 mN·m）")
    P("")
    P("| L (mm) | 钢圈质量 (g) | 摆动总质量 (g) | mgl (N·m/rad) | p (rad/s) | I_w (kg·m²) | 6 V 顶住角 | 最大可救初始角 | 5° 时最大轮速 |")
    P("|---|---|---|---|---|---|---|---|---|")
    for L in (0.08, 0.10, 0.12):
        for rm in (0.05, 0.08, 0.12):
            dd = r1_design(L=L, ring_mass=rm)
            mr, c, _ = best_gains(dd)
            r5 = simulate(dd, c, 5.0)
            wtxt = f"{r5.max_wheel:.0f} rad/s" if r5.ok else "救不回"
            P(f"| {L*1000:.0f} | {rm*1000:.0f} | {dd.m_rot*1000:.0f} | {dd.mgl:.3f} | {dd.p:.1f} | {dd.I_w:.2e} | "
              f"{hold_angle_deg(dd, 6.0):.1f}° | {mr:.1f}° | {wtxt} |")
    P("")
    P("## 7. 配重（转轴下方）作为“难度旋钮”")
    P("")
    P("| 配重 | mgl | p (rad/s) | 最大可救初始角 |")
    P("|---|---|---|---|")
    for mcw in (0.0, 0.03, 0.06):
        dd = replace(R1, m_cw=mcw, l_cw=0.04, name=f"R1+配重{mcw*1000:.0f}g@40mm")
        mr, c, _ = best_gains(dd)
        P(f"| {mcw*1000:.0f} g @ 40 mm | {dd.mgl:.3f} | {dd.p:.1f} | {mr:.1f}° |")
    P("")

    path = Path(__file__).with_name("sizing_results.md")
    path.write_text("\n".join(out) + "\n", encoding="utf-8")
    print("\n".join(out))
    print(f"\n写入 {path}")


if __name__ == "__main__":
    main()
