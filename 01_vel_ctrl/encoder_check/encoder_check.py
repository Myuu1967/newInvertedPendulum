#!/usr/bin/env python3
"""
encoder_check.py  -  ロータリーエンコーダ回転角リアルタイムプロッター

encoder_check ファームの CSV を受信し、車軸回転角をリアルタイム表示する。
  出力列: t_ms, count, angle_deg

Usage:
    python encoder_check.py [port] [-w seconds]

Keys:
    r : カウントリセット（ファームへ送信）
    q : 終了
"""

import sys
import argparse
import threading
from collections import deque

import serial
import serial.tools.list_ports
import matplotlib.pyplot as plt
import matplotlib.animation as animation


def select_port(arg=None):
    if arg:
        return arg
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("Error: no serial port found")
        sys.exit(1)
    if len(ports) == 1:
        print(f"Auto-selected: {ports[0].device}")
        return ports[0].device
    print("Available ports:")
    for i, p in enumerate(ports):
        print(f"  {i}: {p.device}  {p.description}")
    return ports[int(input("Select number: "))].device


def serial_reader(ser, t_buf, angle_buf, count_ref, lock, stop_event):
    """バックグラウンドスレッドでシリアル受信・バッファに積む"""
    while not stop_event.is_set():
        try:
            raw = ser.readline()
        except Exception:
            break
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if line.startswith("#"):
            print(f"  {line}")
            continue
        parts = line.split(",")
        if len(parts) != 3:
            continue
        try:
            t_ms    = int(parts[0])
            count   = int(parts[1])
            angle   = float(parts[2])
        except ValueError:
            continue
        with lock:
            t_buf.append(t_ms / 1000.0)
            angle_buf.append(angle)
            count_ref[0] = count


def main():
    parser = argparse.ArgumentParser(description="Encoder angle real-time plot")
    parser.add_argument("port", nargs="?", help="Serial port (e.g. COM3)")
    parser.add_argument("-w", "--window", type=float, default=10.0,
                        help="Time window [s] (default: 10)")
    args = parser.parse_args()

    port = select_port(args.port)
    ser  = serial.Serial(port, 115200, timeout=2.0)
    print(f"Connected: {port}  115200 bps")
    print("r: reset  |  q: quit")

    maxlen  = int(args.window * 30)   # 20Hz × 余裕係数
    t_buf   = deque(maxlen=maxlen)
    a_buf   = deque(maxlen=maxlen)
    cnt_ref = [0]
    lock    = threading.Lock()
    stop    = threading.Event()

    reader = threading.Thread(target=serial_reader,
                              args=(ser, t_buf, a_buf, cnt_ref, lock, stop),
                              daemon=True)
    reader.start()

    # ──── matplotlib セットアップ ────
    fig, ax = plt.subplots(figsize=(10, 5))
    fig.suptitle("Encoder — Wheel Rotation Angle", fontsize=13)

    line_plot, = ax.plot([], [], color="tab:blue", lw=1.5)
    txt_count  = ax.text(0.02, 0.95, "", transform=ax.transAxes,
                         fontsize=11, va="top",
                         bbox=dict(boxstyle="round,pad=0.3", fc="wheat", alpha=0.7))
    txt_angle  = ax.text(0.02, 0.82, "", transform=ax.transAxes,
                         fontsize=11, va="top",
                         bbox=dict(boxstyle="round,pad=0.3", fc="lightcyan", alpha=0.7))

    ax.set_xlabel("time [s]")
    ax.set_ylabel("angle [deg]")
    ax.axhline(0, color="k", lw=0.5, ls="--")
    ax.grid(True)

    def on_key(event):
        if event.key == "r":
            ser.write(b"r")
            with lock:
                t_buf.clear()
                a_buf.clear()
                cnt_ref[0] = 0
            print("  [reset sent]")
        elif event.key == "q":
            stop.set()
            plt.close(fig)

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_):
        with lock:
            ts = list(t_buf)
            as_ = list(a_buf)
            cnt = cnt_ref[0]

        if len(ts) < 2:
            return line_plot, txt_count, txt_angle

        t_now = ts[-1]
        t_min = t_now - args.window

        line_plot.set_data(ts, as_)
        ax.set_xlim(max(0.0, t_min), t_now + 0.1)

        y_span = max(abs(a) for a in as_) if as_ else 10.0
        y_margin = max(y_span * 0.15, 5.0)
        ax.set_ylim(-y_span - y_margin, y_span + y_margin)

        txt_count.set_text(f"count : {cnt:+d}")
        txt_angle.set_text(f"angle : {as_[-1]:+.1f} °")
        return line_plot, txt_count, txt_angle

    ani = animation.FuncAnimation(fig, update, interval=100, blit=False, cache_frame_data=False)

    try:
        plt.tight_layout()
        plt.show()
    finally:
        stop.set()
        ser.close()
        print("Closed.")


if __name__ == "__main__":
    main()
