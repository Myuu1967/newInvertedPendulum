#!/usr/bin/env python3
"""
kf3_design.py  -  車輪速度の3状態 定常カルマンフィルタ設計（θ, ω, d）

モデル（2状態KF に入力外乱 d [V] を追加、d はランダムウォーク）:
    θ̇ = ω,  ω̇ = −a ω + b (u + d),  ḋ = w_d
    u は Karnopp 型の摩擦補償つき入力。張り付き判定は V_eff + d̂ で行う
ノイズ:
    観測  R = q²/12（0.9° 量子化）
    プロセス: ω̇ に白色加速度（強度 qc [rad²/s³]）、ḋ に白色ノイズ（強度 qd [V²/s]）
    Pico 側の Qd は a を無視した近似式（a T = 0.0018 なので誤差は小さい）→ 本スクリプトで Van Loan の厳密解と比較
定常カルマンゲイン（現在推定型）: L = P⁻ Cᵀ / (C P⁻ Cᵀ + R)

1. qc, qd の最尤推定（wheel_ident の 1ms 実測でイノベーションの負の対数尤度）
2. シミュレーション（2状態 qc=1 と比較）: モデルずれ（b +20%、Vf 0.36）時の定常誤差、ストール（V=3V、エンコーダ停止）

Usage:
    python kf3_design.py [wheel_ident の CSV]
"""

import os
import sys
import glob
import numpy as np
from scipy.linalg import solve_discrete_are, expm

import kf_design as kf2

T = kf2.T
Q_ENC = kf2.Q_ENC
R = kf2.R
OA, OB, OVF, OWS = kf2.OA, kf2.OB, kf2.OVF, kf2.OWS
SCALE = kf2.SCALE


def model3():
    a22 = np.exp(-OA * T)
    a12 = (1 - a22) / OA
    b1, b2 = OB / OA * (T - a12), OB * a12
    Ad = np.array([[1.0, a12, b1], [0.0, a22, b2], [0.0, 0.0, 1.0]])
    Bd = np.array([b1, b2, 0.0])
    C = np.array([[1.0, 0.0, 0.0]])
    return Ad, Bd, C


def qd_exact(qc, qd):
    """Van Loan 法で連続系 → 離散 Qd"""
    Ac = np.array([[0.0, 1.0, 0.0], [0.0, -OA, OB], [0.0, 0.0, 0.0]])
    Qc = np.diag([0.0, qc, qd])
    M = np.zeros((6, 6))
    M[:3, :3] = -Ac
    M[:3, 3:] = Qc
    M[3:, 3:] = Ac.T
    E = expm(M * T)
    Phi = E[3:, 3:].T
    return Phi @ E[:3, 3:]


def qd_approx(qc, qd):
    """Pico と同じ近似式（a を無視: 3重積分器）"""
    b = OB
    Q = qc * np.array([[T**3 / 3, T**2 / 2, 0], [T**2 / 2, T, 0], [0, 0, 0]])
    Q += qd * np.array([[b * b * T**5 / 20, b * b * T**4 / 8, b * T**3 / 6],
                        [b * b * T**4 / 8, b * b * T**3 / 3, b * T**2 / 2],
                        [b * T**3 / 6, b * T**2 / 2, T]])
    return Q


def steady_gain3(qc, qd, exact=True):
    Ad, _, C = model3()
    Qd = qd_exact(qc, qd) if exact else qd_approx(qc, qd)
    Pm = solve_discrete_are(Ad.T, C.T, Qd, np.array([[R]]))
    S = float((C @ Pm @ C.T)[0, 0]) + R
    L = (Pm @ C.T).ravel() / S
    return L, S


def pole3(L):
    Ad, _, C = model3()
    z = np.linalg.eigvals((np.eye(3) - np.outer(L, C)) @ Ad)
    return np.sort(-np.log(np.abs(z)) / T)


class KF3:
    """Pico の kf3_update / kf3_set_input と同じ処理"""
    def __init__(self, L):
        self.Ad, self.Bd, _ = model3()
        self.L = L
        self.th = self.w = self.d = self.u = 0.0
        self.stick = True

    def reset(self, y):
        self.th, self.w, self.d, self.u, self.stick = y, 0.0, 0.0, 0.0, True

    def update(self, y):
        if self.stick:
            thm, wm = self.th, 0.0
        else:
            ue = self.u + self.d
            thm = self.th + self.Ad[0, 1] * self.w + self.Bd[0] * ue
            wm = self.Ad[1, 1] * self.w + self.Bd[1] * ue
        e = y - thm
        self.th = thm + self.L[0] * e
        self.w = wm + self.L[1] * e
        self.d = self.d + self.L[2] * e
        return e

    def set_input(self, v):
        vd = v + self.d
        if abs(self.w) >= OWS:
            self.stick, self.u = False, v - OVF * np.sign(self.w)
        elif abs(vd) <= OVF:
            self.stick, self.u = True, 0.0
        else:
            self.stick, self.u = False, v - OVF * np.sign(vd)


class KF2(KF3):
    """2状態（d なし）: L[2]=0 と同じ"""
    def __init__(self, L2):
        super().__init__(np.array([L2[0], L2[1], 0.0]))


def run_nll(L, S, data):
    nll, n = 0.0, 0
    for arr in data:
        pwm, cnt = arr[:, 0], arr[:, 1]
        f = KF3(L)
        f.reset(cnt[0] * Q_ENC)
        for k in range(1, len(cnt)):
            e = f.update(cnt[k] * Q_ENC)
            if k > 500:
                nll += np.log(S) + e * e / S
                n += 1
            s = int(np.sign(pwm[k])) or 1
            f.set_input(pwm[k] / SCALE[s])
    return nll / n


def plant_sim(v_of_t, n, b_scale=1.0, vf=OVF, vs=0.45, stall_from=None, seed=0):
    """真値の車輪（Karnopp 型摩擦、静止摩擦 vs）を 0.1ms で積分し、1ms 毎のカウントを返す"""
    rng = np.random.default_rng(seed)
    a, b = OA, OB * b_scale
    th = w = 0.0
    cnts, ws = [], []
    h = T / 10
    for k in range(n):
        v = v_of_t(k)
        for _ in range(10):
            if stall_from is not None and k >= stall_from:
                w = 0.0
                continue
            if w == 0.0 and abs(v) <= vs:
                continue
            fr = vf * np.sign(w if w != 0.0 else v)
            w_new = w + h * (-a * w + b * (v - fr))
            if w != 0.0 and np.sign(w_new) != np.sign(w):
                w_new = 0.0
            w = w_new + rng.normal(0, 0.02) * np.sqrt(h)   # 小さな加速度外乱
            th += h * w
        cnts.append(int(np.floor(th / Q_ENC)))
        ws.append(w)
    return np.array(cnts), np.array(ws)


def run_open(f, v_of_t, cnts):
    out = []
    f.reset(cnts[0] * Q_ENC)
    for k in range(len(cnts)):
        f.update(cnts[k] * Q_ENC)
        out.append((f.w, f.d))
        f.set_input(v_of_t(k))
    return np.array(out)


def main():
    if len(sys.argv) > 1:
        path = sys.argv[1]
    else:
        here = os.path.dirname(os.path.abspath(__file__))
        path = sorted(glob.glob(os.path.join(here, "..", "wheel_ident", "data", "wheel_ident_*.csv")))[-1]
    data = kf2.load_runs(path)
    print(f"データ: {os.path.basename(path)}（{len(data)} ラン）")

    # Qd 近似の確認
    for qc, qd in [(1.0, 0.1), (1.0, 10.0)]:
        La, _ = steady_gain3(qc, qd, exact=False)
        Le, _ = steady_gain3(qc, qd, exact=True)
        print(f"Qd 近似の確認 qc={qc} qd={qd}: 近似 L={np.round(La, 6)}  厳密 L={np.round(Le, 6)}")

    # 1. 最尤推定
    print(f"\n{'qc':>6} {'qd':>8} {'l_θ':>8} {'l_ω':>8} {'l_d':>8} {'極[rad/s]':>22} {'NLL':>9}")
    res = []
    for qc in [0.32, 1.0, 3.2]:
        for qd in np.logspace(-3, 2, 11):
            L, S = steady_gain3(qc, qd)
            p = pole3(L)
            nll = run_nll(L, S, data)
            res.append((nll, qc, qd, L, p))
            print(f"{qc:6.2f} {qd:8.3g} {L[0]:8.4f} {L[1]:8.3f} {L[2]:8.4f} {p[0]:6.1f},{p[1]:6.1f},{p[2]:6.1f} {nll:9.4f}")
    L2, S2, _ = kf2.steady_gain(1.0)
    nll2, _, _ = kf2.run_filter(L2, S2, data)
    best = min(res, key=lambda r: r[0])
    print(f"\n最尤: qc={best[1]:.3g} qd={best[2]:.3g} → L={np.round(best[3], 6)} 極 {np.round(best[4], 1)}  NLL {best[0]:.4f}")
    print(f"参考: 2状態 qc=1 の NLL {nll2:.4f}")

    # 2. シミュレーション
    cands = [(1.0, 0.1), (1.0, 1.0), (1.0, 10.0), (best[1], best[2])]
    n = 4000

    def v_step(k):
        return 0.0 if k < 200 else (0.6 if k < 2200 else 0.9)

    print("\nシミュ（開ループ, V 0→0.6→0.9V, 3〜4s の平均で評価）  ω̂−ω: 定常誤差 / σ、d̂: 3〜4s 平均")
    cases = [("名目モデル", 1.0, OVF), ("b+20%", 1.2, OVF), ("Vf 0.36", 1.0, 0.36)]
    for name, bs, vf in cases:
        cnts, ws = plant_sim(v_step, n, b_scale=bs, vf=vf)
        sl = slice(3000, 4000)
        r = run_open(KF2(L2), v_step, cnts)
        err = r[:, 0] - ws
        line = f"  {name:10s} 2状態qc1: {err[sl].mean():+.3f}/{err[sl].std():.3f}"
        for qc, qd in cands:
            L, _ = steady_gain3(qc, qd)
            r = run_open(KF3(L), v_step, cnts)
            err = r[:, 0] - ws
            line += f" | qd{qd:.3g}: {err[sl].mean():+.3f}/{err[sl].std():.3f} d̂{r[sl, 1].mean():+.3f}"
        print(line)

    print("\nシミュ（ストール: V=3V、1s 目からエンコーダ停止）  ω̂ の 1.1s / 1.5s / 2s 時点、d̂ 最終値")
    def v_stall(k):
        return 3.0 if k >= 200 else 0.0
    cnts, ws = plant_sim(v_stall, 2000, stall_from=1000)
    r = run_open(KF2(L2), v_stall, cnts)
    print(f"  2状態qc1: ω̂ {r[1100, 0]:.2f} / {r[1500, 0]:.2f} / {r[1999, 0]:.2f}  （真値 0）")
    for qc, qd in cands:
        L, _ = steady_gain3(qc, qd)
        r = run_open(KF3(L), v_stall, cnts)
        print(f"  qd={qd:<6.3g}: ω̂ {r[1100, 0]:.2f} / {r[1500, 0]:.2f} / {r[1999, 0]:.2f}  d̂ {r[1999, 1]:+.2f}")


if __name__ == "__main__":
    main()
