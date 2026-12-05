#!/usr/bin/env python3
"""
aw_design.py  -  ワインドアップ対策の比較シミュレーション（ω̂ フィードバック, Kp0.8/Ki1.44）

プラント・推定は pi_design.py / sf_design.py と同じ（静止摩擦0.46V、クーロン0.30V、K=41、τ=0.56s）。
ステップ 0 → +A（静止から）で、行き過ぎ・90%到達・98%到達を比べる。

方式:
  none      : 積分を ±Vlim で制限するだけ（従来）
  cond      : 条件付き積分（出力が飽和し、積分がさらに同じ向きに増えるときは積分しない）
  backcalc  : バックカリキュレーション  vi += (Ki e + Kt (V_sat − V_unsat)) T
  headroom  : 積分値を [−Vlim − Kp e, Vlim − Kp e] に制限（比例分を差し引いた余裕までしか積分しない）

Usage:
    python aw_design.py
"""

import numpy as np
from pi_design import T, DT, Q, VLIM, OVF, OWS, obs_matrices, to_veff


def sim(mode, amp, kt=0.0, kp=0.8, ki=1.44, t_end=2.5, a=1.8, b=73.0, vf=0.30, vs=0.46):
    a12, a22, b1, b2, l1, l2 = obs_matrices(50.0)
    n = int(t_end / T)
    th = w = 0.0
    oth = ow = ou = 0.0
    stick = True
    vi = veff = 0.0
    ws = np.zeros(n)
    for k in range(n):
        ref = 0.0 if k * T < 0.2 else amp
        for _ in range(20):
            if w == 0.0:
                dw = 0.0 if abs(veff) <= vs else b * (veff - vf * np.sign(veff))
            else:
                dw = -a * w + b * (veff - vf * np.sign(w))
            wn = w + dw * DT
            if w != 0.0 and np.sign(wn) != np.sign(w):
                wn = 0.0
            th += w * DT
            w = wn
        cnt = int(np.floor(th / Q))
        y = cnt * Q
        if stick:
            thm, wm = oth, 0.0
        else:
            thm, wm = oth + a12 * ow + b1 * ou, a22 * ow + b2 * ou
        e_o = y - thm
        oth, ow = thm + l1 * e_o, wm + l2 * e_o
        e = ref - ow
        if mode == "cond":
            vt = vi + ki * e * T
            vp = kp * e + vt
            if not ((vp > VLIM and e > 0) or (vp < -VLIM and e < 0)):
                vi = vt
            vi = np.clip(vi, -VLIM, VLIM)
        elif mode == "backcalc":
            vu = kp * e + vi
            vs_ = np.clip(vu, -VLIM, VLIM)
            vi += (ki * e + kt * (vs_ - vu)) * T
        elif mode == "headroom":
            vi = np.clip(vi + ki * e * T, -VLIM - kp * e, VLIM - kp * e)
            vi = np.clip(vi, -VLIM, VLIM)
        else:
            vi = np.clip(vi + ki * e * T, -VLIM, VLIM)
        V = float(np.clip(kp * e + vi, -VLIM, VLIM))
        veff = to_veff(V)
        if abs(ow) >= OWS:
            stick, ou = False, veff - OVF * np.sign(ow)
        elif abs(veff) <= OVF:
            stick, ou = True, 0.0
        else:
            stick, ou = False, veff - OVF * np.sign(veff)
        ws[k] = w
    t = np.arange(n) * T - 0.2
    m = t >= 0
    os_ = ws[m].max() / amp * 100 - 100
    t90 = t[m][np.argmax(ws[m] >= 0.9 * amp)] * 1000
    i98 = np.where(np.abs(ws[m] - amp) > 0.02 * amp)[0]
    t98 = t[m][i98[-1] + 1] * 1000 if len(i98) and i98[-1] + 1 < m.sum() else np.nan
    return os_, t90, t98


def main():
    print("ステップ 0→+A、Kp0.8/Ki1.44、ω̂ フィードバック（行き過ぎ / 90%到達 / ±2%に入って以降出ない時刻）")
    cases = [("none", 0), ("cond", 0), ("headroom", 0),
             ("backcalc", 1.0), ("backcalc", 3.0), ("backcalc", 10.0), ("backcalc", 30.0)]
    for amp in (10.0, 20.0):
        print(f"--- A = {amp:.0f} rad/s")
        for mode, kt in cases:
            o, t9, t98 = sim(mode, amp, kt)
            lab = f"{mode}" + (f" Kt={kt:g}" if mode == "backcalc" else "")
            print(f"  {lab:<16}: {o:+5.1f}% / {t9:4.0f}ms / 整定(±2%) {t98:5.0f}ms")


if __name__ == "__main__":
    main()
