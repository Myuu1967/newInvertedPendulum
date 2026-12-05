#!/usr/bin/env python3
"""
pend_ident.py  -  吊り下げ振動試験（振子の慣性モーメント同定）

機体を逆さに吊り、車輪を固定して本体を車軸まわりに振らせる（振幅は ±10° 程度まで）。
受信フォーマット: t_us,ay,az,gx,cnt,mode   （pend_ident.c, 2ms周期）
    エンコーダ角 = cnt × 0.9 [deg]（車輪固定なので振れ角そのもの）
    ジャイロ角速度 = gx × 500/32767 [deg/s]

解析（a キー）: 直近 window 秒のうち、|角速度| 最大の点以降の自由振動に減衰正弦波を当てはめる
    rate(t) = A·e^(−σt)·sin(ωd·t + φ) + c   （ジャイロ）
    θ(t)    = A·e^(−σt)·cos(ωd·t + φ) + c   （エンコーダ角、確認用）
    ωn = √(ωd² + σ²),  ζ = σ/ωn
    車軸まわりの慣性（本体＋モーター2個分の減速比換算慣性）: I = M·g·rp / ωn²
      M  = 機体の総質量（タイヤ込み）、rp = 機体全体（タイヤ込み）の重心と車軸の距離
      （タイヤの重心は車軸上なので M·rp = 本体質量 × 本体の重心距離）
    1周期ごとの周期・振幅も表示: 振幅の比が一定 → 粘性減衰、差が一定 → クーロン摩擦（ギア）

Keys（グラフウィンドウ、またはターミナルで入力して Enter）:
    c : モーター空転（コースト）   b : モーター短絡ブレーキ   r : エンコーダを0に
    a : 解析                       q : 終了（CSV保存）

    転がり振子（タイヤを板に載せ、車輪と本体が一体で接地点まわりに揺れる。エンコーダ≈0）は --rw を指定:
      I_eff = M·g·rp/ωn² = I_cm + M·(rp − Rw)²  →  I_cm（重心まわり）, I_axle = I_cm + M·rp²

使い方:
    python pend_ident.py COM9 --rp 0.050             （車軸まわりの振子）
    python pend_ident.py COM9 --rp 0.050 --rw 0.028  （タイヤを板に載せた転がり振子）
"""

import os
import sys
import csv
import argparse
import threading
from collections import deque
from datetime import datetime

import numpy as np
import serial
import serial.tools.list_ports
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from scipy.optimize import curve_fit

plt.rcParams['font.family'] = ['Meiryo', 'MS Gothic', 'sans-serif']
plt.rcParams['keymap.quit'] = []
plt.rcParams['keymap.save'] = []
for k in ('keymap.back', 'keymap.fullscreen', 'keymap.home', 'keymap.pan', 'keymap.zoom',
          'keymap.grid', 'keymap.yscale', 'keymap.xscale'):
    plt.rcParams[k] = []

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(SCRIPT_DIR, "data")
GYRO_SCALE = 500.0 / 32767.0
ENC_DEG = 0.9
G = 9.8
HEADER = ["t_us", "ay", "az", "gx", "cnt", "mode"]


def select_port(arg=None):
    if arg:
        return arg
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("Error: シリアルポートが見つかりません")
        sys.exit(1)
    if len(ports) == 1:
        print(f"自動選択: {ports[0].device}")
        return ports[0].device
    print("利用可能なポート:")
    for i, p in enumerate(ports):
        print(f"  {i}: {p.device}  {p.description}")
    return ports[int(input("番号を選択: "))].device


_lock = threading.Lock()
_rows = []          # 全受信行
_meta = []          # Pico の # 行（CSV先頭に保存）
_stop = threading.Event()
_req = deque()      # ターミナルからのコマンド（GUIスレッドで処理）


def serial_reader(ser):
    while not _stop.is_set():
        try:
            raw = ser.readline()
        except Exception:
            break
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if line.startswith("#"):
            print(f"  Pico: {line}")
            with _lock:
                if _rows:
                    _meta.append(f"t_us={_rows[-1][0]} {line}")
                else:
                    _meta.append(line)
            continue
        parts = line.split(",")
        if len(parts) != len(HEADER):
            continue
        try:
            vals = [int(p) for p in parts]
        except ValueError:
            continue
        if not 0 <= vals[0] < (1 << 32):   # 受信が混ざって崩れた行（t_us が32bitを超える）を捨てる
            continue
        with _lock:
            _rows.append(vals)


def stdin_reader():
    while not _stop.is_set():
        try:
            s = input().strip().lower()
        except (EOFError, KeyboardInterrupt):
            break
        if s:
            _req.append(s)
            if s == "q":
                break


def unwrap_t(t_us):
    """32bit の us カウンタの折り返しを補正して秒に"""
    t = np.asarray(t_us, dtype=np.int64)
    d = np.diff(t)
    d[d < -(1 << 31)] += (1 << 32)
    return np.concatenate(([0], np.cumsum(d))) / 1e6 + t[0] / 1e6


def damped_sin(t, A, sig, wd, ph, c):
    return A * np.exp(-sig * t) * np.sin(wd * t + ph) + c


def periods_table(t, y):
    """上向きゼロクロス（平均を引いた y）から1周期ごとの周期と振幅（その周期の最大−最小の半分）"""
    y0 = y - np.mean(y)
    idx = np.where((y0[:-1] < 0) & (y0[1:] >= 0))[0]
    tc = t[idx] - y0[idx] * (t[idx + 1] - t[idx]) / (y0[idx + 1] - y0[idx])
    out = []
    for i in range(len(tc) - 1):
        m = (t >= tc[i]) & (t < tc[i + 1])
        out.append((tc[i + 1] - tc[i], (y[m].max() - y[m].min()) / 2))
    return out


def analyze(mass, rp, window, rw=None):
    with _lock:
        if len(_rows) < 200:
            return "データ不足"
        a = np.array(_rows[-int(window * 500):], dtype=float)
    t = unwrap_t(a[:, 0])
    rate = a[:, 3] * GYRO_SCALE
    ang = a[:, 4] * ENC_DEG

    # 自由振動の区間: |rate| 最大の点の後の最初のピークから、包絡線が5%未満になるまで
    i_max = int(np.argmax(np.abs(rate - np.median(rate))))
    seg_t, seg_r, seg_a = t[i_max:], rate[i_max:], ang[i_max:]
    if seg_t[-1] - seg_t[0] < 2.0:
        return "自由振動の区間が短すぎます（2秒以上必要）"
    amp0 = abs(seg_r[0] - np.median(rate))
    # 0.5秒窓の包絡線
    n_w = 250
    env = np.array([np.ptp(seg_r[i:i + n_w]) / 2 for i in range(0, len(seg_r) - n_w, 25)])
    below = np.where(env < 0.05 * amp0)[0]
    i_end = (below[0] * 25 + n_w) if len(below) else len(seg_r)
    seg_t, seg_r, seg_a = seg_t[:i_end], seg_r[:i_end], seg_a[:i_end]
    tt = seg_t - seg_t[0]

    # 初期値: ゼロクロスから周期、ピーク比から減衰
    per = periods_table(tt, seg_r)
    if len(per) < 2:
        return "振動を検出できません"
    Td0 = np.median([p for p, _ in per])
    wd0 = 2 * np.pi / Td0
    sig0 = max(np.log(per[0][1] / max(per[-1][1], 1e-6)) / max(tt[-1], 1e-3), 0.01)
    c0 = np.mean(seg_r)
    try:
        pr, _ = curve_fit(damped_sin, tt, seg_r, p0=[amp0, sig0, wd0, np.pi / 2, c0], maxfev=20000)
        res_r = seg_r - damped_sin(tt, *pr)
    except RuntimeError:
        return "当てはめ失敗（ジャイロ）"
    A, sig, wd, ph, c = pr
    sig = abs(sig)
    wn = np.hypot(wd, sig)
    zeta = sig / wn

    # エンコーダ角でも同じ当てはめ（cos 形 = sin 形の位相違い）
    try:
        pa, _ = curve_fit(damped_sin, tt, seg_a, p0=[np.ptp(seg_a) / 2, sig, wd, 0.0, np.mean(seg_a)], maxfev=20000)
        wd_a, sig_a = pa[2], abs(pa[1])
        wn_a = np.hypot(wd_a, sig_a)
    except RuntimeError:
        wn_a = np.nan
        wd_a = sig_a = np.nan

    out = [f"=== 自由振動 {tt[-1]:.1f}s, {len(per)}周期, 初期振幅 角速度{amp0:.0f}deg/s / 角度{np.ptp(seg_a[:450]) / 2:.1f}deg ===",
           f"ジャイロ当てはめ: Td={2 * np.pi / wd:.4f}s  ωd={wd:.3f}  σ={sig:.4f}  ζ={zeta:.4f}  ωn={wn:.3f} rad/s"
           f"  残差σ={res_r.std():.2f}deg/s  オフセット{c:+.2f}deg/s",
           f"エンコーダ当てはめ: Td={2 * np.pi / wd_a:.4f}s  σ={sig_a:.4f}  ωn={wn_a:.3f} rad/s"]
    if rp and rw:
        Ie = mass * G * rp / wn ** 2
        Icm = Ie - mass * (rp - rw) ** 2
        out.append(f"転がり振子: I_eff = M·g·rp/ωn² = {Ie:.4e}  →  I_cm = I_eff − M(rp−Rw)² = {Icm:.4e},"
                   f"  I_axle = I_cm + M·rp² = {Icm + mass * rp ** 2:.4e} kg·m²")
    elif rp:
        I = mass * G * rp / wn ** 2
        out.append(f"車軸まわり慣性 I = M·g·rp/ωn² = {mass:.4f}×{G}×{rp:.4f}/{wn:.3f}² = {I:.5e} kg·m²"
                   f"（エンコーダ: {mass * G * rp / wn_a ** 2:.5e}）")
        out.append(f"粘性減衰係数 c = 2ζωn·I = {2 * zeta * wn * I:.3e} N·m·s/rad")
    out.append("周期ごと [周期s / 角速度振幅deg/s / 前周期との比 / 差]:")
    prev = None
    for k, (p, am) in enumerate(per):
        r = f"{am / prev:.3f}" if prev else "  -  "
        d = f"{prev - am:6.1f}" if prev else "   -  "
        out.append(f"  {k + 1:2d}: {p:.4f}  {am:7.1f}  {r}  {d}")
        prev = am
    return "\n".join(out)


def save_csv():
    with _lock:
        rows = list(_rows)
        meta = list(_meta)
    if not rows:
        return
    os.makedirs(DATA_DIR, exist_ok=True)
    fname = os.path.join(DATA_DIR, f"pend_ident_{datetime.now():%Y%m%d_%H%M%S}.csv")
    with open(fname, "w", newline="", encoding="utf-8") as f:
        for m in meta:
            f.write(f"# {m}\n")
        w = csv.writer(f)
        w.writerow(HEADER)
        w.writerows(rows)
    print(f"保存: {fname} ({len(rows)}行)")


def main():
    parser = argparse.ArgumentParser(description="吊り下げ振動試験")
    parser.add_argument("port", nargs="?", help="シリアルポート (例 COM9)")
    parser.add_argument("--mass", type=float, default=0.4763, help="機体の総質量 [kg]（タイヤ込み）")
    parser.add_argument("--rp", type=float, default=None, help="機体全体の重心と車軸の距離 [m]")
    parser.add_argument("--rw", type=float, default=None, help="タイヤ半径 [m]（転がり振子として解析）")
    parser.add_argument("-w", "--window", type=float, default=20.0, help="表示・解析の時間幅 [s]")
    args = parser.parse_args()

    port = select_port(args.port)
    ser = serial.Serial(port, 115200, timeout=2.0)
    print(f"接続: {port}")
    print("c: 空転  b: ブレーキ  r: エンコーダ0  a: 解析  q: 終了(CSV保存)"
          "   ※グラフウィンドウでキー、またはここで入力して Enter")
    if args.rp is None:
        print("注意: --rp 未指定のため慣性モーメントは計算しません（周期・減衰のみ）")

    reader = threading.Thread(target=serial_reader, args=(ser,), daemon=True)
    reader.start()
    threading.Thread(target=stdin_reader, daemon=True).start()

    fig, axs = plt.subplots(2, 1, figsize=(13, 8), sharex=True)
    fig.suptitle("吊り下げ振動試験（車輪固定）", fontsize=12)
    ln_a, = axs[0].plot([], [], color="tab:blue", lw=1.0)
    axs[0].set_ylabel("エンコーダ角 [deg]")
    ln_r, = axs[1].plot([], [], color="tab:orange", lw=1.0)
    axs[1].set_ylabel("ジャイロ角速度 [deg/s]")
    axs[1].set_xlabel("時間 [s]")
    for ax in axs:
        ax.grid(True)
    txt_mode = axs[0].text(0.01, 0.95, "", transform=axs[0].transAxes, va="top",
                           bbox=dict(boxstyle="round", fc="lightyellow", alpha=0.85))
    txt_res = fig.text(0.5, 0.5, "", ha="center", va="center", fontsize=9, family="MS Gothic",
                       bbox=dict(boxstyle="round,pad=0.6", fc="lightyellow", ec="orange", lw=2, alpha=0.95),
                       visible=False)

    def command(k):
        if k in ("c", "b", "r"):
            ser.write((k + "\n").encode())
        elif k == "a":
            res = analyze(args.mass, args.rp, args.window, args.rw)
            print("\n" + res + "\n")
            txt_res.set_text(res + "\n\n（任意のキーで閉じる）")
            txt_res.set_visible(True)
            fig.canvas.draw_idle()
        elif k == "q":
            _stop.set()
            plt.close(fig)

    def on_key(event):
        if txt_res.get_visible() and event.key not in ("a", "q"):
            txt_res.set_visible(False)
            fig.canvas.draw_idle()
            return
        if event.key:
            command(event.key)

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_):
        while _req:
            command(_req.popleft())
        with _lock:
            if len(_rows) < 2:
                return
            a = np.array(_rows[-int(args.window * 500):], dtype=float)
        t = unwrap_t(a[:, 0])
        ln_a.set_data(t, a[:, 4] * ENC_DEG)
        ln_r.set_data(t, a[:, 3] * GYRO_SCALE)
        for ax in axs:
            ax.relim()
            ax.autoscale_view()
        txt_mode.set_text(f"モーター: {'短絡ブレーキ' if a[-1, 5] else '空転'}")

    ani = animation.FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    plt.tight_layout()
    plt.show()

    _stop.set()
    reader.join(timeout=1.0)
    ser.close()
    save_csv()


if __name__ == "__main__":
    main()
