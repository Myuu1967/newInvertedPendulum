#!/usr/bin/env python3
"""
observer_design.py  -  車輪速度オブザーバ（2状態＋摩擦補償）のゲイン L 設計と比較シミュレーション

モデル（wheel_ident で同定, 低速域・空転）:
    θ̇ = ω,  ω̇ = −a ω + b (V − Vf·sgn ω)      a = 1/τ = 1.8, b = K/τ = 73, Vf = 0.30V
離散化: ZOH, 周期 T = 1ms。観測 y = θ（エンコーダ角）
オブザーバ（予測→補正、現在推定型）:
    摩擦補償の2方式:
      lin:     u = V − Vf·sat(ω̂/ω_s)                     ω_s = 0.5 rad/s（0付近は直線でつなぐ）
      karnopp: |ω̂| ≥ ω_s なら u = V − Vf·sgn(ω̂)
               |ω̂| < ω_s かつ |V| ≤ Vf なら張り付き（予測速度 ω⁻ = 0, θ⁻ = θ̂）
               |ω̂| < ω_s かつ |V| > Vf なら u = V − Vf·sgn(V)
    x⁻ = Ad x̂ + Bd u
    x̂  = x⁻ + L (y − θ⁻)          L = [l_θ, l_ω]
    誤差の動き: (I − L C) Ad の固有値（極）を z = exp(−p T)（重根）に置いて L を決める

比較シミュレーション（真のプラントを 50us 刻み、θ は 0.9° 量子化、静止摩擦あり）:
    1) 速度段差 V 0.47→0.56V（約5→10 rad/s）: 遅れ・定常ノイズ σ
    2) 摩擦がモデルより 10% 大きい場合（Vf 0.33V）の定常ずれ
    3) 摩擦補償なしオブザーバとの比較
    比較対象: 現行方式（50ms差分 + 70点MA, 1ms毎）

Usage:
    python observer_design.py            # 表を出力
    python observer_design.py --plot     # 波形も表示
"""

import argparse
import numpy as np
from scipy.signal import cont2discrete

A_C = 1.8           # 1/τ
B_C = 73.0          # K/τ
VF = 0.30           # クーロン摩擦 [V]
W_S = 0.5           # 摩擦補償の符号を直線でつなぐ幅 [rad/s]
T = 0.001
DT_SIM = 50e-6
Q_ENC = np.radians(0.9)

POLES_RAD_S = [20, 30, 50, 100, 200]


def discrete_model(T):
    Ac = np.array([[0.0, 1.0], [0.0, -A_C]])
    Bc = np.array([[0.0], [B_C]])
    C = np.array([[1.0, 0.0]])
    Ad, Bd, *_ = cont2discrete((Ac, Bc, C, np.zeros((1, 1))), T, method="zoh")
    return Ad, Bd.ravel(), C


def design_L(Ad, C, p):
    """(I − L C) Ad の極を z = exp(−p T)（重根）に置く L（アッカーマン法, 現在推定型）"""
    z = np.exp(-p * T)
    Ct = C @ Ad
    O = np.vstack([Ct, Ct @ Ad])
    phi = Ad @ Ad - 2 * z * Ad + z * z * np.eye(2)
    return phi @ np.linalg.inv(O) @ np.array([0.0, 1.0])


def sat(x):
    return np.clip(x, -1.0, 1.0)


def simulate(V_fn, vf_true, observers, t_end=4.0):
    """observers: {名前: (L, 補償方式 None/'lin'/'karnopp')}。戻り値: t, ω_true, {名前: ω̂}"""
    Ad, Bd, _ = discrete_model(T)
    n_sub = int(round(T / DT_SIM))
    n = int(round(t_end / T))
    th, om = 0.0, 0.0
    x_hat = {k: np.zeros(2) for k in observers}
    out = {k: np.zeros(n) for k in observers}
    out["現行(50ms差分+MA70)"] = np.zeros(n)
    om_true = np.zeros(n)
    hist, ma, ms = [0] * 51, [0] * 70, 0
    for k in range(n):
        V = V_fn(k * T)
        for _ in range(n_sub):
            if om == 0.0 and abs(V) <= vf_true:
                dom = 0.0
            else:
                s = np.sign(om) if om != 0.0 else np.sign(V)
                dom = -A_C * om + B_C * (V - vf_true * s)
            om_new = om + dom * DT_SIM
            if om != 0.0 and np.sign(om_new) != np.sign(om) and abs(V) <= vf_true:
                om_new = 0.0
            th += om * DT_SIM
            om = om_new
        cnt = int(np.floor(th / Q_ENC))
        y = cnt * Q_ENC
        om_true[k] = om
        for name, (L, comp) in observers.items():
            xh = x_hat[name]
            if comp == "karnopp" and abs(xh[1]) < W_S and abs(V) <= VF:
                xm = np.array([xh[0], 0.0])                     # 張り付き
            else:
                if comp == "karnopp":
                    f = VF * np.sign(xh[1]) if abs(xh[1]) >= W_S else VF * np.sign(V)
                elif comp == "lin":
                    f = VF * sat(xh[1] / W_S)
                else:
                    f = 0.0
                xm = Ad @ xh + Bd * (V - f)
            x_hat[name] = xm + L * (y - xm[0])
            out[name][k] = x_hat[name][1]
        hist = hist[1:] + [cnt]
        raw = hist[-1] - hist[0] if k >= 50 else 0
        ms += raw - ma[0]
        ma = ma[1:] + [raw]
        out["現行(50ms差分+MA70)"][k] = ms * Q_ENC / (0.05 * 70)
    return np.arange(n) * T, om_true, out


def lag_ms(t, ref, est, t0, frac=0.632):
    v0 = np.mean(ref[(t > t0 - 0.3) & (t < t0)])
    v1 = np.mean(ref[t > t_end_ss(t)])
    lvl = v0 + frac * (v1 - v0)
    def t_reach(sig):
        idx = np.where((t >= t0) & (sig >= lvl))[0]
        return t[idx[0]] if len(idx) else np.nan
    return (t_reach(est) - t_reach(ref)) * 1000.0


def t_end_ss(t):
    return t[-1] - 1.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()

    Ad, Bd, C = discrete_model(T)
    print(f"モデル: ω̇ = −{A_C} ω + {B_C} (V − {VF}·sgnω),  T={T*1e3:.0f}ms")
    print(f"  Ad = [[{Ad[0,0]:.6f}, {Ad[0,1]:.6e}], [{Ad[1,0]:.1f}, {Ad[1,1]:.6f}]]")
    print(f"  Bd = [{Bd[0]:.6e}, {Bd[1]:.6e}]\n")

    obs = {}
    for p in POLES_RAD_S:
        L = design_L(Ad, C, p)
        obs[f"p={p} karnopp"] = (L, "karnopp")
        print(f"p={p:4d} rad/s: l_θ={L[0]:.6f}  l_ω={L[1]:9.4f}")
    L50 = design_L(Ad, C, 50)
    obs["p=50 lin"] = (L50, "lin")
    obs["p=50 補償なし"] = (L50, None)
    print()

    # 約5 rad/s で回してから 2s で約10 rad/s へ（回転中の段差）
    V_fn = lambda tt: 0.47 if tt < 2.0 else 0.56
    t, w, est = simulate(V_fn, VF, obs)
    _, w_m, est_m = simulate(V_fn, VF * 1.1, obs)

    ss = t >= 3.0
    print(f"{'方式':<20}{'遅れ63%[ms]':>12}{'定常σ[rad/s]':>14}{'定常ずれ[rad/s]':>16}{'摩擦+10%時ずれ':>16}")
    for name in est:
        lag = lag_ms(t, w, est[name], 2.0)
        sig = np.std(est[name][ss] - w[ss])
        bias = np.mean(est[name][ss] - w[ss])
        bias_m = np.mean(est_m[name][ss] - w_m[ss])
        print(f"{name:<20}{lag:>12.1f}{sig:>14.3f}{bias:>16.3f}{bias_m:>16.3f}")
    print("\n条件: V 0.47→0.56V（約5→10rad/s）、θ量子化0.9°、真値50us刻み・静止摩擦あり。摩擦+10%は Vf 0.33V")

    # 停止保持: 約10rad/s から V=0.21V（静止摩擦未満, 実機の残留積分相当）に下げて停止させる
    V_stop = lambda tt: 0.56 if tt < 2.0 else 0.21
    t2, w2, est2 = simulate(V_stop, VF, obs)
    hold = t2 >= 3.0
    print("\n停止保持（V 0.56→0.21V、真の ω=0 になった後 t≥3s）")
    print(f"{'方式':<20}{'|ω̂|平均':>10}{'|ω̂|最大':>10}{'真のω':>8}")
    for name in est2:
        print(f"{name:<20}{np.mean(np.abs(est2[name][hold])):>10.3f}"
              f"{np.max(np.abs(est2[name][hold])):>10.3f}{np.max(np.abs(w2[hold])):>8.3f}")

    if args.plot:
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(12, 6))
        ax.plot(t, w, "k", lw=2, label="true")
        for name, sig in est.items():
            label = name.replace("現行(50ms差分+MA70)", "current").replace(" 補償なし", " nocomp")
            ax.plot(t, sig, lw=1, label=label)
        ax.set_xlim(1.8, 3.0); ax.set_ylabel("omega [rad/s]"); ax.set_xlabel("time [s]")
        ax.grid(True); ax.legend(fontsize=8)
        plt.tight_layout(); plt.show()


if __name__ == "__main__":
    main()
