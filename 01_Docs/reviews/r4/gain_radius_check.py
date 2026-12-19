"""第 4 轮证据：用固件里实际写的两套增益（src/momentum_main.cpp kWheels），算 0–24 ms 固定延时下最坏谱半径和 30 ms 时的谱半径。
从 01_Docs/calc 目录运行：  cd 01_Docs/calc && python3 ../reviews/r4/gain_radius_check.py"""
import sys; sys.path.insert(0, '.')
import numpy as np, cart_sim as cs
from flywheel_small_study import design
sets = {85: dict(kB=[-44.64, -4.685, -37.18, -17.29], kC=[[-34.93, -5.547, 29.48, -24.30, -0.1608], [-84.35, -8.762, -160.9, -56.01, -0.2007]]),
        100: dict(kB=[-41.86, -4.355, -39.44, -16.68], kC=[[-31.81, -3.666, 35.66, -10.27, -0.1438], [-80.82, -8.661, -231.5, -65.96, -0.2882]])}
for Dm, g in sets.items():
    d, _, _ = design(Dm); cs.MGL, cs.JP, cs.IW, cs.ML, cs.M_PEND = d.mgl, d.J_p, d.I_w, d.sum_ml, d.m_rot
    for m, K in (("B", np.array([g['kB']])), ("C", np.array(g['kC']))):
        print(f"D{Dm} {m}: worst 0-24 ms {max(cs.delayed_radius(m, K, n) for n in cs.ROBUST_DELAYS):.6f}   30 ms {cs.delayed_radius(m, K, 15):.6f}")
