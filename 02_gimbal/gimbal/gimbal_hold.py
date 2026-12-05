#!/usr/bin/env python3
"""
gimbal_hold.py  -  Step 2: 保持のハンチング・低速の引っかかりの対策をシミュで比べる

実機（183330 prof3）で見えたハンチング:
  0° 保持で 1.8° ずれて張り付く → 積分が 0.3〜0.8s かけて増える → 静止摩擦（約0.45V）で滑り出す
  → 動き出すと動摩擦（CW 0.11V）しか要らないので勢いで反対側へ 1.8° 行き過ぎ → また張り付く

プラント（実機に合わせた、gimbal_design.py の対称 0.30/0.45 より実機寄り）:
  ω̇ = −a ω + b (v_eff − 摩擦)、v_eff = V ± PWM オフセット（CCW 15/215.1, CW 10/210.9）
  動摩擦 CCW 0.27 / CW 0.11 V（KF-B の d̂ から）、静止摩擦 CCW 0.45 / CW 0.35 V（動き出し直前の v_eff の中央値）
制御: gimbal.c ctrl=1 と同じ（KF-A、積分型サーボ、fr 0.20/0.10、ka、sr=0）＋対策
  idb : 保持中（|ω_ref| < wfc）だけ、|e| < idb [deg] なら積分を止める（不感帯）
  icut: 保持中に張り付きから滑り出したら（エンコーダが動いたら）I を icut [V] だけ動いた向きと逆に減らす
        （静止摩擦と動摩擦の差の分、勢いで行き過ぎるのを防ぐ）

使い方: python gimbal_hold.py
"""

import os
import sys
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SCRIPT_DIR)
from gimbal_design import KF3, prof_one, PROF_LEN, PROF_NAME, A, B, T, Q_ENC, VLIM  # noqa: E402
from gimbal_eval import metrics  # noqa: E402

FC = {1: 0.27, -1: 0.11}       # 動摩擦 [V]（v_eff 基準）
FS = {1: 0.45, -1: 0.35}       # 静止摩擦 [V]
OFF = {1: 15 / 215.1, -1: 10 / 210.9}
K = (7.40, 0.427, 12.0)
FR = {1: 0.20, -1: 0.10}       # 制御の動摩擦補償（オフセット別）
WFC = np.radians(2.0)


def sim(p, idb=0.0, icut=0.0, ka=1.0, seed=0, fs_scale=1.0):
    rng = np.random.default_rng(seed)
    h = 1e-4
    nsub = int(T / h)
    th = w = 0.0
    kf = KF3()
    I = 0.0
    k1, k2, kI = K
    y_prev, still_ms = 0.0, 0
    fs = {s: FS[s] * fs_scale for s in FS}
    log = []
    th += rng.uniform(0, Q_ENC)   # エンコーダの刻みに対する初期位置
    th0 = np.floor(th / Q_ENC) * Q_ENC
    for k in range(int(PROF_LEN[p] / T)):
        t = k * T
        r, wd, ad = prof_one(p, t)
        th_ref, w_ref, a_ref = th0 + np.radians(r), np.radians(wd), np.radians(ad)
        y = np.floor(th / Q_ENC) * Q_ENC
        kf.update(y)
        e = th_ref - kf.th
        hold = abs(w_ref) < WFC
        # 滑り出し検出（保持中、200ms 以上止まっていたあとエンコーダが動いた）
        if y != y_prev:
            if hold and still_ms >= 200 and icut > 0:
                I -= icut * np.sign(y - y_prev)
            still_ms = 0
        else:
            still_ms += 1
        y_prev = y
        rr = np.clip(w_ref / WFC, -1, 1)
        vc = rr * (FR[1] if w_ref > 0 else FR[-1])
        v_un = k1 * e + k2 * (w_ref - kf.w) + (A * w_ref + ka * a_ref) / B + I + vc
        V = float(np.clip(v_un, -VLIM, VLIM))
        if not (hold and abs(e) < np.radians(idb)):
            I += T * (kI * e + 1.0 * (V - v_un))
        ve = V + OFF[1] if V > 0 else (V - OFF[-1] if V < 0 else 0.0)
        kf.set_input(ve)
        for _ in range(nsub):
            if w == 0.0:
                s = np.sign(ve)
                if s == 0 or abs(ve) <= fs[int(s)]:
                    continue
                fr = FC[int(s)] * s
            else:
                fr = FC[int(np.sign(w))] * np.sign(w)
            wn = w + h * (-A * w + B * (ve - fr))
            w = 0.0 if (w != 0.0 and np.sign(wn) != np.sign(w)) else wn
            th += h * w
        if k % 10 == 0:
            log.append((t, r, np.degrees(np.floor(th / Q_ENC) * Q_ENC - th0), V))
    return np.array(log)


def run(label, **kw):
    out = []
    for p in (1, 2, 3, 4):
        ms = []
        for seed in range(3):
            lg = sim(p, seed=seed, **kw)
            ms.append(metrics(lg[:, 0], lg[:, 1], lg[:, 2], lg[:, 3]))
        rms = np.mean([m["rms"] for m in ms])
        hold = np.nanmean([m["hold"] for m in ms]) if p == 3 else np.nan
        out.append(f"{rms:5.2f}" + (f"（保持 {hold:4.2f}）" if p == 3 else ""))
    print(f"  {label:28s}" + "  ".join(out))


def main():
    print("誤差 RMS [deg]（初期位置3通りの平均）  prof1 / prof2 / prof3（保持）/ prof4")
    print("実機の新基準: 0.7〜0.85 / 1.4〜1.7 / 0.8〜1.0（保持 1.0〜1.3） / 0.8〜1.0")
    run("今（対策なし）")
    run("静止摩擦 ×0.67（参考: 0.30/0.23）", fs_scale=0.67)
    for db in (0.5, 1.0, 1.5):
        run(f"(a) 不感帯 idb={db}°", idb=db)
    for c in (0.1, 0.2, 0.3):
        run(f"(b) 滑り出しで I 減 icut={c}V", icut=c)
    for db, c in ((1.0, 0.2), (1.5, 0.2)):
        run(f"(c) idb={db}° + icut={c}V", idb=db, icut=c)


if __name__ == "__main__":
    main()
