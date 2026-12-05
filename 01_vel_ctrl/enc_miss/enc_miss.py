#!/usr/bin/env python3
"""
enc_miss.py  -  エンコーダ取りこぼし検出 (読み取り周期 10/20/50/100/200us 並行比較)

入力: 整数 → 右モーターPWM (-1023〜1023, 0=停止) / r → カウンタリセット / q → 停止して終了
      停止中に0以外を入力すると計測開始(#RUN)、0で停止(#STOP)。CSVの run 列で区別
表示: 車軸回転数・各周期の取りこぼし回数・10usデコーダとのカウント差
終了時に全データをCSV保存

Usage:
    python enc_miss.py [port]
"""

import sys
import csv
import threading
from datetime import datetime

import serial
import serial.tools.list_ports

PERIODS = [10, 20, 50, 100, 200]
HEADER = ["t_ms", "pwm", "rpm"] + [f"c{p}" for p in PERIODS] + [f"m{p}" for p in PERIODS]


def select_port(arg=None):
    if arg:
        return arg
    ports = list(serial.tools.list_ports.comports())
    if not ports:
        print("Error: シリアルポートが見つかりません")
        sys.exit(1)
    print("利用可能なポート:")
    for i, p in enumerate(ports):
        print(f"  {i}: {p.device}  {p.description}")
    return ports[int(input("番号を選択: "))].device


def reader(ser, rows, stop):
    run = 0
    while not stop.is_set():
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("utf-8", errors="replace").strip()
        if not line:
            continue
        if line.startswith("#"):
            if line.startswith("#RUN"):
                run += 1
            print(line)
            continue
        vals = line.split(",")
        if len(vals) != len(HEADER):
            continue
        rows.append([run] + vals)
        n = len(PERIODS)
        c = [int(v) for v in vals[3:3 + n]]
        m = [int(v) for v in vals[3 + n:]]
        miss = " ".join(f"{p}us={x}" for p, x in zip(PERIODS, m))
        diff = " ".join(f"{p}us={ci - c[0]:+d}" for p, ci in zip(PERIODS[1:], c[1:]))
        print(f"pwm={int(vals[1]):+5d} rpm={float(vals[2]):7.1f} | miss: {miss} | diff: {diff}")


def main():
    port = select_port(sys.argv[1] if len(sys.argv) > 1 else None)
    ser = serial.Serial(port, 115200, timeout=0.5)
    rows = []
    stop = threading.Event()
    th = threading.Thread(target=reader, args=(ser, rows, stop), daemon=True)
    th.start()
    print("PWM整数を入力 (0=停止) / r=リセット / q=終了")

    try:
        while True:
            cmd = input().strip()
            if cmd.lower() == "q":
                break
            if cmd:
                ser.write(f"{cmd}\n".encode())
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        ser.write(b"0\n")
        stop.set()
        th.join(timeout=1.0)
        ser.close()

    if rows:
        fname = f"enc_miss_{datetime.now():%Y%m%d_%H%M%S}.csv"
        with open(fname, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["run"] + HEADER)
            w.writerows(rows)
        print(f"保存: {fname} ({len(rows)}行)")


if __name__ == "__main__":
    main()
