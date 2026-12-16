"""三种模式的运动轨迹（从 01_Docs/calc 里的仿真取），给 3D 动画用。
输出 动画/traj.json：{A|B|C: {"dt":0.02, "th":[...], "x":[...], "wa":[...]}}
θ 从竖直向上量（rad，向 +X 倒为正），x 小车位置（m），wa 飞轮相对摆臂转过的角度（rad）。"""
import json, math, os, sys
from dataclasses import replace
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "01_Docs", "calc"))
import cart_sim as CS  # noqa: E402
import swingup_sim as SS  # noqa: E402
import pendulum_sizing as ps  # noqa: E402
import flywheel_size_study as FS  # noqa: E402

FPS = 50
HOLD0, HOLD1 = 1.0, 2.0   # 开头静止、结尾平衡的秒数


def resample(tr, t_end):
    out = dict(th=[], x=[], wa=[])
    n = int(HOLD0 * FPS)
    th0 = tr[0][1]
    for _ in range(n):
        out["th"].append(th0); out["x"].append(0.0); out["wa"].append(0.0)
    wa, j, tprev = 0.0, 0, 0.0
    k = 0
    while k / FPS <= t_end:
        t = k / FPS
        while j + 1 < len(tr) and tr[j + 1][0] <= t:
            j += 1
            wa += tr[j][3] * (tr[j][0] - tr[j - 1][0])
        out["th"].append(round(tr[j][1], 4)); out["x"].append(round(tr[j][2], 5)); out["wa"].append(round(wa, 3))
        k += 1
    return out


def main():
    res = {}
    tr = []
    m, I = FS.fw(85)  # 默认飞轮 Ø85（Design_Review 第 8 节）
    d = replace(ps.V3, m_wheel=m, I_w=I + FS.ROTOR_I, tau_f=0.0015)
    CS.MGL, CS.JP, CS.IW, CS.ML, CS.M_PEND = d.mgl, d.J_p, d.I_w, d.sum_ml, d.m_rot
    r = SS.run(d, 12.0, trace=tr, pump_volt=6.5)  # 固件默认：平衡上限 12 V，起摆 6.5 V
    print("A", r["why"], r["t_catch"])
    res["A"] = resample(tr, tr[-1][0])
    for m in "BC":
        tr = []
        r = CS.simulate(m, a_swing=8.0, trace=tr)
        print(m, r.why, r.t_catch)
        res[m] = resample(tr, min(tr[-1][0], r.t_catch + 4.0))
    for m in res:
        res[m]["dt"] = 1 / FPS
        print(m, len(res[m]["th"]) / FPS, "s")
    json.dump(res, open(os.path.join(HERE, "动画", "traj.json"), "w"), separators=(",", ":"))


if __name__ == "__main__":
    main()
