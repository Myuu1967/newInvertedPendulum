#!/usr/bin/env python3
"""
vel_check.py  -  車輪角速度リアルタイム表示

encoder_check ファームの CSV を受信してプロットする。
ファーム側で３点後退差分により角速度を算出済み (h=10ms)。

出力フォーマット: t_ms,count,angle_deg,omega_deg_s

上段: 車輪角度 [deg]
下段: 車輪角速度 [deg/s]

Usage:
    python vel_check.py [port] [-w seconds]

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


# 受信データを積む共有バッファ
_buf_lock = threading.Lock()
_buf = deque()   # (t_s, angle_ave, omega_ave)
_stop = threading.Event()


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
            print(f"  {line}")
            continue
        parts = line.split(",")
        if len(parts) != 4:
            continue
        try:
            t_s   = int(parts[0]) / 1000.0
            angle = float(parts[2])
            omega = float(parts[3])
        except ValueError:
            continue
        with _buf_lock:
            _buf.append((t_s, angle, omega))


def main():
    parser = argparse.ArgumentParser(description="Wheel angular velocity display")
    parser.add_argument("port", nargs="?", help="Serial port (e.g. COM3)")
    parser.add_argument("-w", "--window", type=float, default=10.0,
                        help="Time window [s] (default: 10)")
    args = parser.parse_args()

    port = select_port(args.port)
    ser  = serial.Serial(port, 115200, timeout=2.0)
    print(f"Connected: {port}  115200 bps")
    print("r: reset  |  q: quit")

    reader = threading.Thread(target=serial_reader, args=(ser,), daemon=True)
    reader.start()

    # プロット用バッファ (表示ウィンドウ分だけ保持)
    maxlen = int(args.window * 110)   # 100Hz + マージン
    t_buf     = deque(maxlen=maxlen)
    angle_buf = deque(maxlen=maxlen)
    omega_buf = deque(maxlen=maxlen)

    fig, (ax_a, ax_w) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    fig.suptitle("encoder_check — angle & angular velocity (3-point diff)", fontsize=13)

    line_a, = ax_a.plot([], [], color="tab:blue",   lw=1.5)
    line_w, = ax_w.plot([], [], color="tab:orange",  lw=1.5)

    txt_a = ax_a.text(0.02, 0.93, "", transform=ax_a.transAxes, fontsize=10,
                      va="top", bbox=dict(boxstyle="round,pad=0.3", fc="lightcyan", alpha=0.8))
    txt_w = ax_w.text(0.02, 0.93, "", transform=ax_w.transAxes, fontsize=10,
                      va="top", bbox=dict(boxstyle="round,pad=0.3", fc="wheat", alpha=0.8))

    ax_a.set_ylabel("angle [deg]")
    ax_a.axhline(0, color="k", lw=0.5, ls="--")
    ax_a.grid(True)

    ax_w.set_ylabel("omega [deg/s]")
    ax_w.set_xlabel("time [s]")
    ax_w.axhline(0, color="k", lw=0.5, ls="--")
    ax_w.grid(True)

    def on_key(event):
        if event.key == "r":
            ser.write(b"r")
            with _buf_lock:
                _buf.clear()
            t_buf.clear(); angle_buf.clear(); omega_buf.clear()
            print("  [reset sent]")
        elif event.key == "q":
            _stop.set()
            plt.close(fig)

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_):
        with _buf_lock:
            new_items = list(_buf)
            _buf.clear()

        if not new_items:
            return line_a, line_w, txt_a, txt_w

        for t_s, angle, omega in new_items:
            t_buf.append(t_s)
            angle_buf.append(angle)
            omega_buf.append(omega)

        ts = list(t_buf)
        as_ = list(angle_buf)
        ws  = list(omega_buf)

        if len(ts) < 2:
            return line_a, line_w, txt_a, txt_w

        t_now = ts[-1]
        t_min = t_now - args.window

        line_a.set_data(ts, as_)
        line_w.set_data(ts, ws)

        ax_a.set_xlim(max(0.0, t_min), t_now + 0.1)

        span_a = max(abs(v) for v in as_) if as_ else 10.0
        ax_a.set_ylim(-span_a - max(span_a * 0.15, 5), span_a + max(span_a * 0.15, 5))

        span_w = max(abs(v) for v in ws) if ws else 50.0
        ax_w.set_ylim(-span_w - max(span_w * 0.15, 10), span_w + max(span_w * 0.15, 10))

        txt_a.set_text(f"angle : {as_[-1]:+.1f} °")
        txt_w.set_text(f"omega : {ws[-1]:+.1f} °/s")

        return line_a, line_w, txt_a, txt_w

    ani = animation.FuncAnimation(fig, update, interval=100,
                                  blit=False, cache_frame_data=False)

    try:
        plt.tight_layout()
        plt.show()
    finally:
        _stop.set()
        ser.close()
        print("Closed.")


if __name__ == "__main__":
    main()
