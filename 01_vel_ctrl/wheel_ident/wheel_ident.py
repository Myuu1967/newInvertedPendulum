#!/usr/bin/env python3
"""
wheel_ident.py  -  車輪モデル同定（低速域・空転）: 回転中の PWM 段差応答から K, τ, 摩擦 Vf を推定

各ラン: PWM P1(3s) → P2(3s) → P1(3s)。Pico がエンコーダカウントを 1ms 毎に送る
解析:
  - 定常速度: 各区間の最後 1.5s の θ を直線あてはめ（推定遅れなし）
  - 時定数 τ: 段差後の θ(t) に一次遅れの積分形をあてはめ
        θ = θ0 + ω_ss t + (ω0 − ω_ss) τ (1 − e^(−t/τ))
  - 方向ごとに全定常点 (V_eff, ω_ss) を直線あてはめ: ω_ss = K (V_eff − Vf)
    V_eff = PWM / PWM_VOLT_SCALE（不感帯補償なし）
  - モデル: ω̇ = −(1/τ) ω + (K/τ) (V − Vf·sgn ω)

Usage:
    python wheel_ident.py                       # 既定の段差列を自動実行
    python wheel_ident.py --steps 100:120,-90:-110
    python wheel_ident.py --analyze data/wheel_ident_XXXX.csv   # 保存済みCSVを再解析
"""

import os
import sys
import csv
import time
import argparse
from datetime import datetime

import numpy as np
import serial
import serial.tools.list_ports
from scipy.optimize import curve_fit

SCALE = {1: 215.1, -1: 210.9}       # PWM_VOLT_SCALE CCW / CW
Q_RAD = np.radians(0.9)
SEG_S = 3.0
DEFAULT_STEPS = [(100, 120), (120, 140), (140, 170),
                 (-90, -110), (-110, -130), (-130, -160)]
DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")


def find_port(arg):
    if arg:
        return arg
    for p in serial.tools.list_ports.comports():
        if p.vid == 0x2E8A:     # Raspberry Pi (Pico USB CDC)
            print(f"自動選択: {p.device}  {p.description}")
            return p.device
    print("Pico の USB ポートが見つかりません。利用可能なポート:")
    for p in serial.tools.list_ports.comports():
        print(f"  {p.device}  {p.description}")
    sys.exit(1)


def run_one(ser, p1, p2):
    ser.reset_input_buffer()
    ser.write(f"{p1} {p2}\n".encode())
    rows = []
    t_end = time.time() + SEG_S * 3 + 10
    started = False
    while time.time() < t_end:
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if not line:
            continue
        if line.startswith("#RUN"):
            started = True
            print(f"  {line}")
            continue
        if line.startswith("#END"):
            return rows
        if line.startswith("#"):
            print(f"  {line}")
            continue
        if started:
            try:
                t, pwm, cnt = (int(x) for x in line.split(","))
                rows.append((t, pwm, cnt))
            except ValueError:
                pass
    print("  タイムアウト")
    return rows


def theta_model(t, th0, w0, wss, tau):
    return th0 + wss * t + (w0 - wss) * tau * (1.0 - np.exp(-t / tau))


def slope(t, th):
    return np.polyfit(t, th, 1)[0]


def analyze_run(t_ms, pwm, cnt):
    t = np.asarray(t_ms) / 1000.0
    th = np.asarray(cnt) * Q_RAD
    p = np.asarray(pwm)
    p1, p2 = p[0], p[len(p) // 2]
    s = int(np.sign(p1))
    v1, v2 = p1 / SCALE[s], p2 / SCALE[s]
    res = {"p1": int(p1), "p2": int(p2), "v1": v1, "v2": v2, "dir": s}
    w = {}
    for k, (a, b) in enumerate(((SEG_S - 1.5, SEG_S), (2 * SEG_S - 1.5, 2 * SEG_S), (3 * SEG_S - 1.5, 3 * SEG_S))):
        m = (t > a) & (t <= b)
        w[k] = slope(t[m], th[m])
    res["w_p1"], res["w_p2"], res["w_p1b"] = w[0], w[1], w[2]
    fits = {}
    for name, ts, w0, wss in (("up", SEG_S, w[0], w[1]), ("down", 2 * SEG_S, w[1], w[2])):
        m = (t > ts) & (t <= ts + SEG_S)
        tt = t[m] - ts
        try:
            popt, _ = curve_fit(theta_model, tt, th[m], p0=(th[m][0], w0, wss, 0.2),
                                bounds=([-np.inf, -100, -100, 0.005], [np.inf, 100, 100, 3.0]))
            fits[name] = popt
            res[f"tau_{name}"] = popt[3]
        except RuntimeError:
            res[f"tau_{name}"] = np.nan
    res["K_inc"] = (res["w_p2"] - 0.5 * (res["w_p1"] + res["w_p1b"])) / (v2 - v1)
    return res, fits


def load_csv(path):
    runs = {}
    with open(path) as f:
        for r in csv.DictReader(f):
            runs.setdefault(int(r["run"]), []).append((int(r["t_ms"]), int(r["pwm"]), int(r["count"])))
    return [runs[k] for k in sorted(runs)]


def report(all_runs, plot=True):
    results = []
    print(f"\n{'run':>3} {'P1→P2':>11} {'V1→V2[V]':>13} {'ω1':>7} {'ω2':>7} {'ω1b':>7} {'K_inc':>7} {'τ_up':>7} {'τ_dn':>7}")
    for i, rows in enumerate(all_runs, 1):
        t, p, c = zip(*rows)
        res, fits = analyze_run(t, p, c)
        results.append((res, fits, rows))
        print(f"{i:>3} {res['p1']:>5}→{res['p2']:<5} {res['v1']:+.3f}→{res['v2']:+.3f} "
              f"{res['w_p1']:+7.2f} {res['w_p2']:+7.2f} {res['w_p1b']:+7.2f} {res['K_inc']:7.1f} "
              f"{res['tau_up']*1000:6.0f}ms {res['tau_down']*1000:5.0f}ms")
    print("\n== 方向ごとのまとめ  ω_ss = K (V_eff − Vf)")
    for s, name in ((1, "CCW"), (-1, "CW ")):
        pts = [(r["v1"], r["w_p1"]) for r, _, _ in results if r["dir"] == s] + \
              [(r["v2"], r["w_p2"]) for r, _, _ in results if r["dir"] == s] + \
              [(r["v1"], r["w_p1b"]) for r, _, _ in results if r["dir"] == s]
        if len(pts) < 2:
            continue
        v, w = np.array(pts).T
        K, c0 = np.polyfit(v, w, 1)
        Vf = -c0 / K
        taus = [x for r, _, _ in results if r["dir"] == s for x in (r["tau_up"], r["tau_down"]) if np.isfinite(x)]
        tau = float(np.median(taus)) if taus else np.nan
        print(f"  {name}: K={K:.1f} rad/s/V  Vf={Vf:+.3f}V  τ(中央値)={tau*1000:.0f}ms "
              f"→ ω̇ = −{1/tau:.2f} ω + {K/tau:.1f} (V − Vf·sgnω)")
    if plot:
        import matplotlib.pyplot as plt
        n = len(results)
        fig, axs = plt.subplots(n, 1, figsize=(11, 2.4 * n), sharex=True, squeeze=False)
        for ax, (res, fits, rows) in zip(axs[:, 0], results):
            t = np.array([r[0] for r in rows]) / 1000.0
            th = np.array([r[2] for r in rows]) * Q_RAD
            w10 = (th[10:] - th[:-10]) / 0.01           # 10ms 差分（表示用）
            ax.plot(t[10:] - 0.005, w10, color="0.6", lw=0.6, label="omega (10ms diff)")
            for name, ts in (("up", SEG_S), ("down", 2 * SEG_S)):
                if name in fits:
                    tt = np.linspace(0, SEG_S, 300)
                    th0, w0, wss, tau = fits[name]
                    ax.plot(ts + tt, wss + (w0 - wss) * np.exp(-tt / tau), "r", lw=1.5)
            ax.set_ylabel("rad/s")
            ax.set_title(f"PWM {res['p1']}→{res['p2']}→{res['p1']}  K_inc={res['K_inc']:.1f}  "
                         f"tau up/down={res['tau_up']*1000:.0f}/{res['tau_down']*1000:.0f}ms", fontsize=9)
            ax.grid(True)
        axs[-1, 0].set_xlabel("time [s]")
        plt.tight_layout()
        plt.show()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", nargs="?")
    ap.add_argument("--steps", help="例: 100:120,-90:-110")
    ap.add_argument("--analyze", help="保存済みCSVを再解析")
    ap.add_argument("--noplot", action="store_true")
    args = ap.parse_args()

    if args.analyze:
        report(load_csv(args.analyze), plot=not args.noplot)
        return

    steps = DEFAULT_STEPS
    if args.steps:
        steps = [tuple(int(x) for x in s.split(":")) for s in args.steps.split(",")]

    port = find_port(args.port)
    ser = serial.Serial(port, 115200, timeout=0.5)
    time.sleep(0.5)
    print(f"段差 {len(steps)} 本を実行（各 {SEG_S*3:.0f}s）。車輪が浮いていることを確認してください")
    all_runs = []
    try:
        for i, (p1, p2) in enumerate(steps, 1):
            print(f"[{i}/{len(steps)}] PWM {p1} → {p2} → {p1}")
            rows = run_one(ser, p1, p2)
            if rows:
                all_runs.append(rows)
            time.sleep(1.0)
    except KeyboardInterrupt:
        print("中断")
    finally:
        ser.write(b"s\n")
        ser.close()

    if not all_runs:
        return
    os.makedirs(DATA_DIR, exist_ok=True)
    fname = os.path.join(DATA_DIR, f"wheel_ident_{datetime.now():%Y%m%d_%H%M%S}.csv")
    with open(fname, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["run", "t_ms", "pwm", "count"])
        for i, rows in enumerate(all_runs, 1):
            for r in rows:
                w.writerow([i, *r])
    print(f"保存: {fname}")
    report(all_runs, plot=not args.noplot)


if __name__ == "__main__":
    main()
