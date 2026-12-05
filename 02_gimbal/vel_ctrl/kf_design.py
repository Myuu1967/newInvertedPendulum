#!/usr/bin/env python3
"""
kf_design.py  -  車輪速度の定常（時不変）カルマンフィルタ設計（2状態: θ, ω）

モデル（vel_ctrl.c のオブザーバと同じ）:
    x = [θ, ω],  x⁻ = Ad x̂ + Bd u,  y = θ（エンコーダ角）
    u は Karnopp 型の摩擦補償つき入力（|ω̂|≥0.5: V−Vf·sgnω̂ / 張り付き / 動き出し）
ノイズ:
    観測  R  = q²/12（0.9° 量子化）
    プロセス: ω̇ に白色の加速度外乱（強度 qc [rad²/s³]）→ Qd = qc [[T³/3, T²/2], [T²/2, T]]
定常カルマンゲイン（現在推定型, Pico の x̂ = x⁻ + L (y − θ⁻) の L と同じ）:
    P⁻ = DARE の解,  L = P⁻ Cᵀ / (C P⁻ Cᵀ + R)

qc の推定: wheel_ident の実測（1ms 毎の PWM とエンコーダカウント）でフィルタを回し、
イノベーション e = y − θ⁻ の負の対数尤度 Σ(log S + e²/S) が最小になる qc を選ぶ（S = C P⁻ Cᵀ + R）。

Usage:
    python kf_design.py [wheel_ident の CSV]   （省略時は ../wheel_ident/data の最新）
"""

import os
import sys
import csv
import glob
import numpy as np
from scipy.linalg import solve_discrete_are

T = 0.001
Q_ENC = np.radians(0.9)
R = Q_ENC ** 2 / 12.0
OA, OB, OVF, OWS = 1.8, 73.0, 0.30, 0.5
SCALE = {1: 215.1, -1: 210.9}


def model():
    a22 = np.exp(-OA * T)
    a12 = (1 - a22) / OA
    Ad = np.array([[1.0, a12], [0.0, a22]])
    Bd = np.array([OB / OA * (T - a12), OB * a12])
    C = np.array([[1.0, 0.0]])
    return Ad, Bd, C


def steady_gain(qc):
    Ad, _, C = model()
    Qd = qc * np.array([[T ** 3 / 3, T ** 2 / 2], [T ** 2 / 2, T]])
    # 予測誤差共分散 P⁻（フィルタ DARE は双対系で解く）
    Pm = solve_discrete_are(Ad.T, C.T, Qd, np.array([[R]]))
    S = float((C @ Pm @ C.T)[0, 0]) + R
    L = (Pm @ C.T).ravel() / S
    return L, S, Pm


def pole_rad_s(L):
    Ad, _, C = model()
    z = np.linalg.eigvals((np.eye(2) - np.outer(L, C)) @ Ad)
    return -np.log(np.abs(z)) / T


def load_runs(path):
    runs = {}
    with open(path) as f:
        for r in csv.DictReader(f):
            runs.setdefault(int(r["run"]), []).append((int(r["pwm"]), int(r["count"])))
    return [np.array(runs[k]) for k in sorted(runs)]


def run_filter(L, S, data):
    Ad, Bd, _ = model()
    nll = 0.0
    n = 0
    innov = []
    for arr in data:
        pwm, cnt = arr[:, 0], arr[:, 1]
        th = cnt[0] * Q_ENC
        w = 0.0
        stick = True
        u = 0.0
        for k in range(1, len(cnt)):
            y = cnt[k] * Q_ENC
            if stick:
                thm, wm = th, 0.0
            else:
                thm, wm = th + Ad[0, 1] * w + Bd[0] * u, Ad[1, 1] * w + Bd[1] * u
            e = y - thm
            th, w = thm + L[0] * e, wm + L[1] * e
            if k > 500:                     # 起動直後（静止からの立ち上がり）は除く
                nll += np.log(S) + e * e / S
                innov.append(e)
                n += 1
            s = int(np.sign(pwm[k])) or 1
            v = pwm[k] / SCALE[s]
            if abs(w) >= OWS:
                stick, u = False, v - OVF * np.sign(w)
            elif abs(v) <= OVF:
                stick, u = True, 0.0
            else:
                stick, u = False, v - OVF * np.sign(v)
    innov = np.array(innov)
    rho1 = np.corrcoef(innov[:-1], innov[1:])[0, 1]
    return nll / n, innov.std(), rho1


def main():
    if len(sys.argv) > 1:
        path = sys.argv[1]
    else:
        here = os.path.dirname(os.path.abspath(__file__))
        path = sorted(glob.glob(os.path.join(here, "..", "wheel_ident", "data", "wheel_ident_*.csv")))[-1]
    data = load_runs(path)
    print(f"データ: {os.path.basename(path)}（{len(data)} ラン）  R = {R:.3e} rad²（√R = {np.sqrt(R):.4f} rad）")
    print(f"{'qc':>9} {'l_θ':>9} {'l_ω':>9} {'等価極[rad/s]':>18} {'NLL/サンプル':>13} {'σ_e[rad]':>9} {'√S':>8} {'ρ1':>6}")
    best = None
    for qc in np.logspace(-1, 4, 21):
        L, S, _ = steady_gain(qc)
        p = pole_rad_s(L)
        nll, se, rho = run_filter(L, S, data)
        print(f"{qc:9.3g} {L[0]:9.5f} {L[1]:9.4f} {p[0]:8.1f},{p[1]:8.1f} {nll:13.4f} {se:9.5f} {np.sqrt(S):8.5f} {rho:6.3f}")
        if best is None or nll < best[0]:
            best = (nll, qc, L, p)
    nll, qc, L, p = best
    print(f"\n最尤: qc = {qc:.3g} rad²/s³  →  L = [{L[0]:.6f}, {L[1]:.4f}]  等価極 {p[0]:.1f}, {p[1]:.1f} rad/s")
    print("参考: 極配置オブザーバ p=50 は L = [0.093532, 2.2124]")


if __name__ == "__main__":
    main()
