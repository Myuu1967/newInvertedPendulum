#!/usr/bin/env python3
"""
gimbal.py  -  ジンバル試験（gimbal.c）の表示・コマンド送信・CSV保存・グラフ

設定: gimbal_config.txt（ctrl/k1/k2/kI/dr/dl/fr_ccw/fr_cw/fl_ccw/fl_cw/sr/sl/sn/wfc/ka/kvf_ccw/kvf_cw/kvs/prof/kp/kd/ki/kt/vlim/lccw/lcw）を接続直後と Pico 起動時に自動送信。c + Enter で読み直して再送信
コマンドを入力して Enter で送信:  g=開始  s=停止  ctrl=0/1（停止中）  k1= k2= kI= dr= dl= fr_ccw= fr_cw= fl_ccw= fl_cw= sr= sl= sn= wfc= ka= kvf_ccw= kvf_cw= kvs= prof=0..5 kp= kd= ki= kt= vlim= lccw= lcw=   （q で終了）
表示: 最新値を1行で上書き。# で始まる行（開始・停止・設定）は改行して表示
終了時（q または USB を抜く）: data/gimbal_YYYYMMDD_HHMMSS.csv に保存し、グラフを表示
  上段: 目標 ref（手: −(P−P0)、prof: プロファイル）、エンコーダ enc、KF θ̂ [deg]  中段: 誤差 ref−enc [deg]（enc 列がない旧形式は ref−W）
  下段: 電圧 V・積分 I・外乱 d̂（KF-A）・d̂B（KF-B 並行計算）・静止摩擦補償 sf
  prof=1〜5: 手で傾けずに内部の目標で動かす（終わると自動停止）。評価は gimbal_eval.py

使い方: python gimbal.py COM9      （グラフなし: --noplot）
       python gimbal.py --plot data/gimbal_xxx.csv   （保存済みCSVのグラフだけ）
"""

import os
import sys
import time
import msvcrt
import threading
from datetime import datetime

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(SCRIPT_DIR, "data")
HEADER = "t_ms,P,Pd,W,Wd,ref,V,run,I,th_hat,w_hat,d_hat,ctrl,VL,sf,enc,seg,w_hatB,d_hatB"
NCOL = 19
CONFIG_FILE = os.path.join(SCRIPT_DIR, "gimbal_config.txt")


def load_config():
    """gimbal_config.txt の key=value 行をコマンド文字列のリストで返す（# 以降はコメント）"""
    cmds = []
    try:
        with open(CONFIG_FILE, encoding="utf-8") as f:
            for line in f:
                line = line.split("#")[0].strip()
                if "=" in line:
                    k, v = line.split("=", 1)
                    cmds.append(f"{k.strip()}={float(v)}")
    except FileNotFoundError:
        print(f"[config] {CONFIG_FILE} がありません（Pico の初期値のまま）")
    return cmds


def plot_csv(fname):
    import numpy as np
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = "MS Gothic"
    rows = []
    with open(fname, encoding="utf-8") as f:
        for line in f:
            if line[:1].isdigit():
                try:
                    r = [float(v) for v in line.split(",")]
                    rows.append(r + [np.nan] * (NCOL - len(r)))   # 旧形式（列が少ない）も読めるように
                except ValueError:
                    pass
    if not rows:
        print("データなし")
        return
    d = np.array(rows)
    t = (d[:, 0] - d[0, 0]) / 1000.0
    run = d[:, 7] > 0.5
    enc = np.where(np.isnan(d[:, 15]), d[:, 3], d[:, 15])   # 旧形式は W（MA7）
    err = np.where(run, d[:, 5] - enc, np.nan)
    if run.any():
        e = err[run]
        ctrls = sorted(set(int(c) for c in d[run, 12] if not np.isnan(c)))
        print(f"運転中 {run.sum() * 0.01:.1f}s（ctrl={ctrls}）: 誤差 RMS {np.sqrt(np.mean(e**2)):.2f}°  "
              f"最大 {np.max(np.abs(e)):.2f}°  |V|平均 {np.mean(np.abs(d[run, 6])):.2f}V  "
              f"|ΔV|平均 {np.mean(np.abs(np.diff(d[run, 6]))):.3f}V/10ms")
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(10, 8))
    ax[0].plot(t, d[:, 5], label="目標 ref")
    ax[0].plot(t, enc, label="車輪 enc（生）")
    ax[0].plot(t, d[:, 9], label="KF θ̂", lw=0.8)
    ax[0].set_ylabel("角度 [deg]"); ax[0].legend(); ax[0].grid()
    ax[1].plot(t, err, color="C2"); ax[1].set_ylabel("誤差 ref−enc [deg]"); ax[1].grid()
    ax[2].plot(t, d[:, 6], color="C3", label="V（右）")
    ax[2].plot(t, d[:, 13], color="C1", label="VL（左）", lw=0.8)
    ax[2].plot(t, d[:, 8], color="C4", label="積分 I")
    ax[2].plot(t, d[:, 11], color="C5", label="外乱 d̂")
    ax[2].plot(t, d[:, 18], color="C6", label="外乱 d̂B（向き別摩擦の KF）", lw=0.8)
    ax[2].plot(t, 0.1 * d[:, 14], color="k", label="静止摩擦補償 sf×0.1", lw=0.6)
    ax[2].legend(); ax[2].set_ylabel("V [V]"); ax[2].set_xlabel("時間 [s]"); ax[2].grid()
    ax[0].set_title(os.path.basename(fname))
    plt.tight_layout()
    plt.show()


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if "--plot" in sys.argv:
        plot_csv(args[0])
        return

    import serial
    port = args[0] if args else "COM9"
    ser = serial.Serial(port, 115200, timeout=0.5)
    print(f"接続: {port}   コマンド入力→Enter: g=開始 s=停止 ctrl=0/1 k1= k2= kI= dr= dl= fr_ccw= fr_cw= fl_ccw= fl_cw= sr= sl= sn= wfc= ka= kvf_ccw= kvf_cw= kvs= prof=0..5 kp= kd= ki= kt= vlim= lccw= lcw=  c=設定ファイル再送信  q=終了")

    def send_config():
        cmds = load_config()
        for c in cmds:
            ser.write((c + "\n").encode())
        print("\r" + " " * 110 + "\r" + "[config] " + "  ".join(cmds))

    send_config()
    stop = threading.Event()
    lock = threading.Lock()
    lines = []
    buf = [""]
    status = [""]

    def redraw():
        print("\r" + (status[0] + "  > " + buf[0]).ljust(110), end="", flush=True)

    def reader():
        n = 0
        while not stop.is_set():
            try:
                raw = ser.readline()
            except Exception:
                break
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").rstrip()
            with lock:
                lines.append(line)
                if line.startswith("#"):
                    print("\r" + " " * 110 + "\r" + line)
                    if line.startswith("# Commands"):   # Pico 起動完了 → 設定を送る
                        send_config()
                    redraw()
                else:
                    n += 1
                    if n % 10 == 0:   # 0.1s 毎に表示更新
                        v = line.split(",")
                        if len(v) >= 13:
                            w = float(v[15]) if len(v) >= 16 else float(v[3])
                            seg = f"seg{v[16]} " if len(v) >= 17 else ""
                            status[0] = (f"ctrl{v[12]} {seg}P={float(v[1]):+6.1f} W={w:+7.1f} ref={float(v[5]):+7.1f} "
                                         f"err={float(v[5]) - w:+6.1f} V={float(v[6]):+5.2f} "
                                         f"d={float(v[11]):+5.2f} {'RUN' if v[7] == '1' else 'stop'}")
                        redraw()

    th = threading.Thread(target=reader, daemon=True)
    th.start()
    try:
        while th.is_alive():   # USB が抜けたら受信スレッドが終わる → 保存して終了
            if msvcrt.kbhit():
                ch = msvcrt.getwch()
                with lock:
                    if ch in ("\r", "\n"):
                        cmd = buf[0].strip()
                        buf[0] = ""
                        if cmd == "q":
                            break
                        if cmd == "c":
                            send_config()
                        elif cmd:
                            ser.write((cmd + "\n").encode())
                    elif ch == "\b":
                        buf[0] = buf[0][:-1]
                    else:
                        buf[0] += ch
                    redraw()
            time.sleep(0.02)
    except (KeyboardInterrupt, serial.SerialException):
        pass
    try:
        ser.write(b"s\n")
        time.sleep(0.2)
    except serial.SerialException:
        pass
    stop.set()
    try:
        ser.close()
    except serial.SerialException:
        pass
    print()
    if lines:
        os.makedirs(DATA_DIR, exist_ok=True)
        fname = os.path.join(DATA_DIR, f"gimbal_{datetime.now():%Y%m%d_%H%M%S}.csv")
        with open(fname, "w", encoding="utf-8") as f:
            f.write(HEADER + "\n" + "\n".join(lines) + "\n")
        print(f"保存: {fname}")
        if "--noplot" not in sys.argv:
            plot_csv(fname)


if __name__ == "__main__":
    main()
