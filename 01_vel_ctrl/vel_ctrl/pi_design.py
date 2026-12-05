#!/usr/bin/env python3
"""
pi_design.py  -  車輪速度 PI ゲインの比較シミュレーション（ω フィードバック vs ω̂ フィードバック）

真のプラント（50us 刻み）:
    ω̇ = −a ω + b (V_eff − Vf·sgnω + d(t))   静止摩擦 Vs（|V_eff| ≤ Vs の間は止まったまま）
    d(t) = D·sin(θ)  … 車輪の回転に同期した外乱（1回転1周期）。D は現状の σ から合わせる
    V_eff = PWM / scale（vel_ctrl と同じくオフセット off_ccw/off_cw を加えて PWM 化）
推定（1ms）:
    ω  : 50ms 差分 + 70点MA（現行）
    ω̂ : 2状態オブザーバ（Karnopp 型摩擦補償, 極 50rad/s）… vel_ctrl.c と同じ式
制御（1ms）: V = Kp e + Ki ∫e、|V| ≤ 3V、積分も ±3V で制限
評価: 0 → +10 rad/s ステップ（静止から）の 行き過ぎ・90%到達、定常（t≥2s）の真の ω の σ

Usage:
    python pi_design.py
"""

import numpy as np

T = 0.001
DT = 50e-6
Q = np.radians(0.9)
SC_CCW, SC_CW = 215.1, 210.9
OFF_CCW, OFF_CW = 15.0, 10.0
VLIM = 3.0

# 観測器のモデル（vel_ctrl.c と同じ）
OA, OB, OVF, OWS = 1.8, 73.0, 0.30, 0.5


def obs_matrices(p):
    a22 = np.exp(-OA * T)
    a12 = (1 - a22) / OA
    b2 = OB * a12
    b1 = OB / OA * (T - a12)
    z = np.exp(-p * T)
    p11 = 1 - 2 * z + z * z
    p12 = a12 * (1 + a22) - 2 * z * a12
    p22 = a22 * a22 - 2 * z * a22 + z * z
    v1, v2 = -1 / a22, 1 / (a12 * a22)
    return a12, a22, b1, b2, p11 * v1 + p12 * v2, p22 * v2


def to_veff(V):
    if V > 0:
        return min(int(V * SC_CCW + OFF_CCW), 1023) / SC_CCW
    if V < 0:
        return -min(int(-V * SC_CW + OFF_CW), 1023) / SC_CW
    return 0.0


def sim(kp, ki, fb, a=1.8, b=73.0, vf=0.30, vs=0.46, D=0.0, ref=10.0, t_end=4.0, obs_p=50.0):
    a12, a22, b1, b2, l1, l2 = obs_matrices(obs_p)
    n = int(t_end / T)
    th = w = 0.0
    hist, ma, ms = [0] * 51, [0] * 70, 0
    oth = ow = ou = 0.0
    stick = True
    vi = 0.0
    veff = 0.0
    w_true = np.zeros(n)
    w_fb = np.zeros(n)
    for k in range(n):
        for _ in range(20):
            if w == 0.0:
                f_in = veff + D * np.sin(th)
                if abs(f_in) <= vs:
                    dw = 0.0
                else:
                    dw = b * (f_in - vf * np.sign(f_in))
            else:
                dw = -a * w + b * (veff - vf * np.sign(w) + D * np.sin(th))
            wn = w + dw * DT
            if w != 0.0 and np.sign(wn) != np.sign(w):
                wn = 0.0
            th += w * DT
            w = wn
        cnt = int(np.floor(th / Q))
        # 現行 ω
        hist = hist[1:] + [cnt]
        raw = hist[-1] - hist[0] if k >= 50 else 0
        ms += raw - ma[0]
        ma = ma[1:] + [raw]
        w_cur = ms * Q / 3.5
        # オブザーバ ω̂
        y = cnt * Q
        if stick:
            thm, wm = oth, 0.0
        else:
            thm, wm = oth + a12 * ow + b1 * ou, a22 * ow + b2 * ou
        e_o = y - thm
        oth, ow = thm + l1 * e_o, wm + l2 * e_o
        # PI
        wf = ow if fb == 1 else w_cur
        e = ref - wf
        vi = np.clip(vi + ki * e * T, -VLIM, VLIM)
        V = float(np.clip(kp * e + vi, -VLIM, VLIM))
        veff = to_veff(V)
        # オブザーバ入力（Karnopp）
        if abs(ow) >= OWS:
            stick, ou = False, veff - OVF * np.sign(ow)
        elif abs(veff) <= OVF:
            stick, ou = True, 0.0
        else:
            stick, ou = False, veff - OVF * np.sign(veff)
        w_true[k] = w
        w_fb[k] = wf
    t = np.arange(n) * T
    os_ = w_true.max() / ref * 100 - 100
    t90 = t[np.argmax(w_true >= 0.9 * ref)] * 1000
    sig = w_true[t >= 2.0].std()
    return os_, t90, sig


def main():
    # 1) 回転同期外乱 D を、現状（Kp0.13/Ki0.35, ω で制御）の真の σ ≈ 0.21（実機の σω̂）に合わせる
    print("外乱振幅 D の合わせ込み（Kp0.13/Ki0.35, ωフィードバック, 真のωのσ → 実機 σω̂≈0.21）")
    for D in (0.01, 0.02, 0.03, 0.04):
        o, t9, s = sim(0.13, 0.35, 0, D=D)
        print(f"  D={D:.2f}V: σ={s:.3f}  (行き過ぎ{o:+.1f}% t90 {t9:.0f}ms)")
    D = float(input("採用する D [V]（Enterで0.02）: ") or 0.02) if False else 0.02

    print(f"\nゲイン比較（D={D}V、真のωで評価: 行き過ぎ% / 90%到達ms / 定常σ）")
    cases = [("ω",  0, 0.13, 0.35)]
    for kp in (0.13, 0.2, 0.3, 0.5, 0.8):
        for r in (1.8, 3.0):
            cases.append(("ω̂", 1, kp, round(kp * r, 3)))
    for name, fb, kp, ki in cases:
        o, t9, s = sim(kp, ki, fb, D=D)
        print(f"  {name} Kp={kp:<5} Ki={ki:<6}: {o:+6.1f}% / {t9:5.0f}ms / σ={s:.3f}")

    print("\nモデル誤差に対する頑健性（ω̂ フィードバック、真のプラントだけ変える）")
    for kp, ki in ((0.3, 0.54), (0.5, 0.9)):
        for lab, kw in (("基準", {}), ("K30(b=54)", {"b": 54.0}), ("K48(b=86)", {"b": 86.0}),
                        ("τ470ms", {"a": 2.13}), ("τ650ms", {"a": 1.54}), ("Vf0.36", {"vf": 0.36})):
            o, t9, s = sim(kp, ki, 1, D=D, **kw)
            print(f"  Kp={kp} Ki={ki} {lab:<10}: {o:+6.1f}% / {t9:5.0f}ms / σ={s:.3f}")


if __name__ == "__main__":
    main()
