#!/usr/bin/env python3
"""
vel_ctrl.py  -  車輪速度PI制御 リアルタイムモニタ

起動時に vel_ctrl_config.txt を読み込み、Picoへパラメータを自動送信します。
  kp=X, ki=X, vlimit=X → Picoのゲイン更新
  off_ccw=X, off_cw=X  → 不感帯補償オフセット [PWM count] 更新
  profile=0 / 1 / 2 / 3 → 一定値ステップ / 矩形波軌道 / 三角波軌道 / 繰り返し（撮影用、止めるまで）
  prof_amp=X           → 軌道の振幅 [rad/s]
  数値 → omega_ref 設定 (Picoへ送信)

使い方:
  1. vel_ctrl_config.txt を編集してパラメータを設定
  2. python vel_ctrl.py [port]
  3. 起動3秒後にconfigがPicoへ自動送信される
  4. Picoで青ボタン押下 → ステップ開始 / 再押しで停止
  5. ターミナルに kp=X など入力してEnter → 実行中でも変更可
  6. q キーで終了・CSV保存

出力フォーマット: t_ms,omega_ref,omega,V,omega_hat,v_sf,omega_hat3,d_hat
  （omega_hat: 速度オブザーバ推定値、v_sf: 静止摩擦補償電圧、omega_hat3/d_hat: 3状態KFの速度・入力外乱[V]（並行計算））
"""

import os
import sys
import csv
import time
import argparse
import threading
from collections import deque
from datetime import datetime

import serial
import serial.tools.list_ports
import matplotlib.pyplot as plt
import matplotlib.animation as animation

plt.rcParams['keymap.save'] = []
plt.rcParams['keymap.home'] = []
plt.rcParams['keymap.quit'] = []

SCRIPT_DIR  = os.path.dirname(os.path.abspath(__file__))
CONFIG_FILE = os.path.join(SCRIPT_DIR, "vel_ctrl_config.txt")

DEFAULT_CONFIG = {
    "kp":        0.1000,
    "ki":        1.0000,
    "vlimit":    3.0000,
    "omega_ref": 10.0000,
    "off_ccw":   170.0000,
    "off_cw":    80.0000,
    "profile":   0.0000,
    "prof_amp":  5.0000,
    "obs_p":     50.0000,
    "fb":        0.0000,
    "sf_v":      0.0000,
    "sf_n":      10.0000,
    "aw":        1.0000,
    "aw_kt":     1.0000,
    "kf_qc":     0.0000,
    "kf3_qc":    1.0000,
    "kf3_qd":    0.1000,
    "stall_d":   1.5000,
}


def load_config():
    config = DEFAULT_CONFIG.copy()
    if os.path.exists(CONFIG_FILE):
        with open(CONFIG_FILE, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                if "=" in line:
                    k, v = line.split("=", 1)
                    k = k.strip().lower()
                    try:
                        config[k] = float(v.strip())
                    except ValueError:
                        pass
    else:
        save_config(config)
        print(f"デフォルト設定を作成: {CONFIG_FILE}")
    return config


def save_config(config):
    with open(CONFIG_FILE, "w", encoding="utf-8") as f:
        f.write("# vel_ctrl 制御パラメータ\n")
        f.write("# vel_ctrl.py 起動時に自動でPicoへ送信されます\n")
        f.write("# 変更後は vel_ctrl.py を再起動してください\n")
        for k, v in config.items():
            f.write(f"{k}={v:.4f}\n")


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


_lock     = threading.Lock()
_queue    = deque()   # (t_ms, omega_ref, omega, V, omega_hat, v_sf, omega_hat3, d_hat)
_stop     = threading.Event()
_all_data = []
_run_meta = []   # (ラン番号, Pico のメッセージ行): CSV の先頭にコメントとして保存
_run_no   = 0


def record_meta(line):
    """計測開始時の設定行（vlimit= を含む # kp=... 行）でラン番号を進め、ランに関係する行を記録"""
    global _run_no
    if line.startswith("# kp=") and "vlimit=" in line and "omega_max=" not in line:
        _run_no += 1
        _run_meta.append((_run_no, line))
    elif _run_no > 0 and line.startswith(("#PROFILE", "#STEP", "#STOP", "#STALL", "# log_drop")):
        _run_meta.append((_run_no, line))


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
            print(f"\n  Pico: {line}")
            with _lock:
                record_meta(line)
            continue
        parts = line.split(",")
        if len(parts) not in (4, 5, 6, 8):
            continue
        try:
            row = (int(parts[0]),) + tuple(float(x) for x in parts[1:]) + (float("nan"),) * (8 - len(parts))
        except ValueError:
            continue
        with _lock:
            _queue.append(row)
            _all_data.append(row)


def stdin_reader(ser):
    while not _stop.is_set():
        try:
            s = input()
        except EOFError:
            break
        s = s.strip()
        if not s:
            continue
        ser.write((s + "\n").encode())


def send_config(ser, config):
    """起動3秒後にconfigパラメータをPicoへ送信"""
    if _stop.is_set():
        return
    params_to_send = ["kp", "ki", "vlimit", "off_ccw", "off_cw", "profile", "prof_amp", "obs_p", "kf_qc", "fb", "sf_v", "sf_n", "aw", "aw_kt", "kf3_qc", "kf3_qd", "stall_d"]
    for k in params_to_send:
        if k in config:
            line = f"{k}={config[k]:.4f}\n"
            ser.write(line.encode())
            time.sleep(0.05)
    # omega_ref は数値として送信
    if "omega_ref" in config:
        ser.write(f"{config['omega_ref']:.2f}\n".encode())


def save_csv(path):
    with open(path, "w", newline="", encoding="utf-8") as f:
        # 各ランの設定（計測開始時に Pico が出力した値）をコメント行で残す。データ行は数字で始まる
        for no, line in _run_meta:
            f.write(f"# run{no}: {line}\n")
        w = csv.writer(f)
        w.writerow(["t_ms", "omega_ref", "omega", "V", "omega_hat", "v_sf", "omega_hat3", "d_hat"])
        for row in _all_data:
            w.writerow([row[0], f"{row[1]:.3f}", f"{row[2]:.4f}", f"{row[3]:.4f}", f"{row[4]:.4f}", f"{row[5]:.3f}",
                        f"{row[6]:.4f}", f"{row[7]:.4f}"])
    print(f"保存: {path}")


def main():
    parser = argparse.ArgumentParser(description="Wheel speed PI controller monitor")
    parser.add_argument("port", nargs="?")
    parser.add_argument("-w", "--window", type=float, default=10.0,
                        help="表示時間窓 [s] (default: 10)")
    args = parser.parse_args()

    config = load_config()
    print(f"設定ファイル: {CONFIG_FILE}")
    print(f"  kp={config['kp']:.4f}  ki={config['ki']:.4f}  "
          f"vlimit={config['vlimit']:.2f}V  omega_ref={config['omega_ref']:.2f}rad/s")
    print(f"  off_ccw={config['off_ccw']:.1f}  off_cw={config['off_cw']:.1f}  "
          f"profile={int(config['profile'])} (0: 一定値 / 1: 矩形波 / 2: 三角波、軌道は20sで自動停止 / 3: 繰り返し)  "
          f"prof_amp={config['prof_amp']:.1f}rad/s")
    print("  (kp=X, ki=X, vlimit=X, off_ccw=X, off_cw=X と入力して実行中に変更可能)\n")

    port = select_port(args.port)
    ser  = serial.Serial(port, 115200, timeout=2.0)
    print(f"接続: {port}\n"
          "3秒後にconfigをPicoへ送信します...\n"
          "Picoで青ボタン → ステップ開始/停止 / q キー → 終了\n")

    threading.Thread(target=serial_reader, args=(ser,), daemon=True).start()
    threading.Thread(target=stdin_reader,  args=(ser,), daemon=True).start()

    # 3秒後にconfigを自動送信 (Picoの2秒startupを待つため)
    threading.Timer(3.0, send_config, args=(ser, config)).start()

    win   = int(args.window * 110)
    t_buf  = deque(maxlen=win)
    wr_buf = deque(maxlen=win)
    w_buf  = deque(maxlen=win)
    v_buf  = deque(maxlen=win)
    wh_buf = deque(maxlen=win)
    w3_buf = deque(maxlen=win)
    d_buf  = deque(maxlen=win)

    fig, (ax_w, ax_v) = plt.subplots(2, 1, figsize=(12, 7), sharex=True)
    fig.suptitle("Wheel Speed PI Control", fontsize=13)

    line_ref, = ax_w.plot([], [], "k--", lw=1.5, label="ω_ref")
    line_w,   = ax_w.plot([], [], color="tab:blue", lw=1.5, label="ω")
    line_wh,  = ax_w.plot([], [], color="tab:green", lw=1.0, label="ω̂ (observer)")
    line_w3,  = ax_w.plot([], [], color="tab:purple", lw=1.0, label="ω̂3 (3-state KF)")
    txt_w = ax_w.text(0.02, 0.95, "", transform=ax_w.transAxes,
                      fontsize=9, va="top",
                      bbox=dict(boxstyle="round,pad=0.3", fc="lightyellow", alpha=0.85))
    ax_w.set_ylabel("ω  [rad/s]")
    ax_w.axhline(0, color="k", lw=0.5, ls="--")
    ax_w.grid(True)
    ax_w.legend(loc="upper right", fontsize=9)

    line_v, = ax_v.plot([], [], color="tab:orange", lw=1.5, label="V_ctrl")
    line_d, = ax_v.plot([], [], color="tab:purple", lw=1.0, label="d̂ (3-state KF)")
    ax_v.axhline( config['vlimit'], color="r", lw=0.8, ls=":", alpha=0.6, label="±V_limit")
    ax_v.axhline(-config['vlimit'], color="r", lw=0.8, ls=":", alpha=0.6)
    ax_v.set_ylabel("V  [V]")
    ax_v.set_xlabel("time  [s]")
    ax_v.axhline(0, color="k", lw=0.5, ls="--")
    ax_v.set_ylim(-config['vlimit'] * 1.4, config['vlimit'] * 1.4)
    ax_v.grid(True)
    ax_v.legend(loc="upper right", fontsize=9)

    def on_key(event):
        if event.key == "q":
            try:
                ser.write(b"stop\n")
            except Exception:
                pass
            _stop.set()
            plt.close(fig)

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_):
        with _lock:
            new = list(_queue)
            _queue.clear()

        if not new:
            return line_ref, line_w, line_wh, line_w3, line_v, line_d, txt_w

        for t_ms, wr, w, v, wh, _sf, w3, dh in new:
            t_buf.append(t_ms / 1000.0)
            wr_buf.append(wr)
            w_buf.append(w)
            v_buf.append(v)
            wh_buf.append(wh)
            w3_buf.append(w3)
            d_buf.append(dh)

        ts = list(t_buf)
        if len(ts) < 2:
            return line_ref, line_w, line_wh, line_w3, line_v, line_d, txt_w

        t_now = ts[-1]
        t_min = t_now - args.window

        line_ref.set_data(ts, list(wr_buf))
        line_w.set_data(ts,   list(w_buf))
        line_wh.set_data(ts,  list(wh_buf))
        line_w3.set_data(ts,  list(w3_buf))
        line_v.set_data(ts,   list(v_buf))
        line_d.set_data(ts,   list(d_buf))

        ax_w.set_xlim(max(0.0, t_min), t_now + 0.1)
        all_w = list(wr_buf) + list(w_buf)
        span  = max(abs(v) for v in all_w) if all_w else 5.0
        ax_w.set_ylim(-span * 1.2 - 1, span * 1.2 + 1)

        wr_now = wr_buf[-1]; w_now = w_buf[-1]; v_now = v_buf[-1]
        txt_w.set_text(f"ω_ref: {wr_now:+.2f} rad/s\n"
                       f"ω:     {w_now:+.2f} rad/s\n"
                       f"ω̂:     {wh_buf[-1]:+.2f} rad/s\n"
                       f"ω̂3:    {w3_buf[-1]:+.2f} rad/s\n"
                       f"d̂:     {d_buf[-1]:+.3f} V\n"
                       f"error: {wr_now - w_now:+.2f} rad/s\n"
                       f"V:     {v_now:+.3f} V")

        return line_ref, line_w, line_wh, line_w3, line_v, line_d, txt_w

    ani = animation.FuncAnimation(fig, update, interval=100,
                                  blit=False, cache_frame_data=False)
    try:
        plt.tight_layout()
        plt.show()
    finally:
        _stop.set()
        try:
            ser.write(b"stop\n")
            time.sleep(0.1)
        except Exception:
            pass
        ser.close()
        if _all_data:
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            data_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
            os.makedirs(data_dir, exist_ok=True)
            save_csv(os.path.join(data_dir, f"vel_ctrl_{ts}.csv"))
        print("終了")


if __name__ == "__main__":
    main()
