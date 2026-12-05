#!/usr/bin/env python3
"""
sf_design.py  -  静止摩擦補償（動き出し時だけ一時的に足す電圧）の比較シミュレーション

補償: オブザーバが張り付き（停止）と判定し、かつ ω_ref ≠ 0 のとき sf_v·sgn(ω_ref) を PI 出力に足す。
      張り付いた位置から ω_ref の向きに sf_n カウント進んだら切る。再び張り付いたら再度入れる。
プラント・推定・制御は pi_design.py と同じ（静止摩擦 0.46V、クーロン 0.30V、ω̂ フィードバック）。

シナリオ:
  1) 0通過: ω_ref = +4 (1s) → 傾き −2 rad/s² で −4 まで（三角波±10 と同じ傾き）
  2) 静止からのステップ: 0 → +10（ω_ref 切替から車輪が動き出すまでの時間）
評価（真の ω）: 0通過で止まっている時間、動き出し時の |ω_ref|、動き出し後の行き過ぎ（ω − ω_ref の最大）、
                動き出し後の ω の符号反転（揺れ）回数、V の符号反転回数

Usage:
    python sf_design.py
"""

import numpy as np
from pi_design import T, DT, Q, VLIM, OVF, OWS, obs_matrices, to_veff


def sim(ref_fn, t_end, kp=0.8, ki=1.44, sf_v=0.0, sf_n=3, a=1.8, b=73.0, vf=0.30, vs=0.46, obs_p=50.0):
    a12, a22, b1, b2, l1, l2 = obs_matrices(obs_p)
    n = int(t_end / T)
    th = w = 0.0
    oth = ow = ou = 0.0
    stick = True
    vi = veff = 0.0
    sf_active, sf_cnt0 = False, 0
    out_w = np.zeros(n); out_ref = np.zeros(n); out_V = np.zeros(n); out_sf = np.zeros(n)
    for k in range(n):
        ref = ref_fn(k * T)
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
        vi = np.clip(vi + ki * e * T, -VLIM, VLIM)
        V = float(np.clip(kp * e + vi, -VLIM, VLIM))
        # 静止摩擦補償
        d = np.sign(ref)
        if sf_v <= 0.0 or d == 0.0:
            sf_active = False
        else:
            if not sf_active and stick:
                sf_active, sf_cnt0 = True, cnt
            if sf_active and (cnt - sf_cnt0) * d >= sf_n:
                sf_active = False
        v_sf = sf_v * d if sf_active else 0.0
        Vout = float(np.clip(V + v_sf, -VLIM, VLIM))
        veff = to_veff(Vout)
        if abs(ow) >= OWS:
            stick, ou = False, veff - OVF * np.sign(ow)
        elif abs(veff) <= OVF:
            stick, ou = True, 0.0
        else:
            stick, ou = False, veff - OVF * np.sign(veff)
        out_w[k], out_ref[k], out_V[k], out_sf[k] = w, ref, Vout, v_sf
    return np.arange(n) * T, out_w, out_ref, out_V, out_sf


def zero_cross_metrics(t, w, ref, V):
    m = t >= 1.0
    stopped = (w == 0.0) & m
    stop_ms = stopped.sum() * T * 1000
    i_stop = np.where(stopped)[0]
    if len(i_stop) == 0:
        return stop_ms, np.nan, np.nan, 0, 0
    i_go = i_stop[-1] + 1
    ref_go = abs(ref[i_go]) if i_go < len(ref) else np.nan
    after = slice(i_go, min(i_go + 1500, len(w)))
    over = np.max(-(w[after] - ref[after]))         # 負方向へ動くので −(ω−ref) が行き過ぎ
    sw = np.sign(w[after]); w_flip = int(np.sum(sw[1:] * sw[:-1] < 0))
    near = (np.abs(ref) < 2.0) & m
    sv = np.sign(V[near]); v_flip = int(np.sum(sv[1:] * sv[:-1] < 0))
    return stop_ms, ref_go, over, w_flip, v_flip


def main():
    ramp = lambda tt: 4.0 if tt < 1.0 else max(4.0 - 2.0 * (tt - 1.0), -4.0)
    step = lambda tt: 0.0 if tt < 0.2 else 10.0
    print("0通過（+4 → 傾き−2rad/s² → −4）、Kp0.8/Ki1.44、ω̂フィードバック")
    print(f"{'sf_v':>5} {'sf_n':>4} {'停止[ms]':>9} {'動き出し|ref|':>13} {'行き過ぎ':>9} {'ω反転':>6} {'V反転':>6} {'ステップ動き出し[ms]':>18}")
    for sf_v in (0.0, 0.1, 0.2, 0.3, 0.4):
        for sf_n in ((3,) if sf_v == 0.0 else (1, 3, 10)):
            t, w, ref, V, _ = sim(ramp, 4.5, sf_v=sf_v, sf_n=sf_n)
            s_ms, rg, ov, wf, vf_ = zero_cross_metrics(t, w, ref, V)
            t2, w2, *_ = sim(step, 0.6, sf_v=sf_v, sf_n=sf_n)
            go = t2[np.argmax(w2 != 0.0)] - 0.2
            print(f"{sf_v:5.2f} {sf_n:4d} {s_ms:9.0f} {rg:13.2f} {ov:+9.3f} {wf:6d} {vf_:6d} {go*1000:18.0f}")


if __name__ == "__main__":
    main()
