#!/usr/bin/env python3
"""
step_resp.py  -  右モーター ステップ応答測定・解析

手順:
  1. 接続後、ターミナルでPWM値を入力 → Picoに送信
  2. Pico側で青ボタンを押す → 5秒計測
  3. 6回繰り返す
  4. 全ラン終了後にCSV保存 + グラフ描画

Usage:
    python step_resp.py [port] [-n runs]
"""

import sys
import time
import csv
import argparse
from datetime import datetime

import numpy as np
import serial
import serial.tools.list_ports
import matplotlib.pyplot as plt
from scipy.optimize import curve_fit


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


def collect_run(ser, pwm_val):
    """PWM値を送信し1ランのデータを収集する。"""
    ser.write(f"{pwm_val}\n".encode())
    print(f"  → PWM={pwm_val:+d} 送信。Picoで青ボタンを押してください...")

    # #RUN が来るまで待つ（ボタン押下待ち: タイムアウト長め）
    ser.timeout = 120.0
    while True:
        raw = ser.readline()
        if not raw:
            print("  タイムアウト。Picoの応答がありません。")
            return None
        line = raw.decode("utf-8", errors="replace").strip()
        if line.startswith("#RUN"):
            print(f"  計測開始: {line}")
            break
        if line:
            print(f"  Pico: {line}")

    # ヘッダ行スキップ
    ser.readline()

    # データ収集 (#END まで)
    ser.timeout = 10.0
    data = []
    while True:
        raw = ser.readline()
        if not raw:
            print("  警告: タイムアウトで収集終了")
            break
        line = raw.decode("utf-8", errors="replace").strip()
        if line == "#END":
            break
        if line.startswith("#"):
            print(f"  Pico: {line}")
            continue
        parts = line.split(",")
        if len(parts) != 4:
            continue
        try:
            data.append((int(parts[0]),
                         float(parts[1]),
                         float(parts[2]),
                         float(parts[3])))
        except ValueError:
            continue

    print(f"  取得: {len(data)} サンプル")
    return data


def fit_step(t_s, omega):
    """ω(t) = ω_ss × (1 - exp(-t/τ)) をフィット。(omega_ss, tau_s) を返す。"""
    n = len(omega)
    if n < 20:
        return float("nan"), float("nan")
    oss_guess = float(np.mean(omega[int(n * 0.75):]))
    tau_guess = float(t_s[n // 4]) if t_s[n // 4] > 0 else 0.3
    try:
        popt, _ = curve_fit(
            lambda t, oss, tau: oss * (1.0 - np.exp(-t / tau)),
            t_s, omega,
            p0=[oss_guess, tau_guess],
            maxfev=8000,
            bounds=([-np.inf, 1e-3], [np.inf, 10.0]),
        )
        return float(popt[0]), float(popt[1])
    except RuntimeError:
        return oss_guess, float("nan")


def plot_results(runs):
    colors = plt.cm.tab10(np.linspace(0, 0.9, len(runs)))

    fig, (ax_v, ax_w) = plt.subplots(2, 1, figsize=(12, 8), sharex=True)
    fig.suptitle("Right Motor Step Response", fontsize=13)

    fit_lines = []

    for i, run in enumerate(runs):
        if not run["data"]:
            continue
        pwm  = run["pwm"]
        data = run["data"]
        col  = colors[i]
        lbl  = f"PWM={pwm:+d}"

        t_ms  = np.array([d[0] for d in data], dtype=float)
        V1    = np.array([d[1] for d in data])
        V2    = np.array([d[2] for d in data])
        omega = np.array([d[3] for d in data])
        t_s   = t_ms / 1000.0
        Vm    = V1 - V2   # モーター端子間電圧

        ax_v.plot(t_s, Vm,    color=col, lw=1.3, label=lbl)
        ax_w.plot(t_s, omega, color=col, lw=1.3, alpha=0.75, label=f"{lbl}")

        # フィット (MA7ラグ ~60ms = 6サンプルをスキップ)
        skip = 6
        if len(t_s) > skip + 20:
            tf   = t_s[skip:] - t_s[skip]
            omf  = omega[skip:]
            oss, tau = fit_step(tf, omf)

            if not (np.isnan(oss) or np.isnan(tau)):
                tc = np.linspace(0, tf[-1], 400)
                oc = oss * (1.0 - np.exp(-tc / tau))
                ax_w.plot(t_s[skip] + tc, oc,
                          color=col, lw=2.2, ls="--")

                Vm_ss = float(np.mean(Vm[int(len(Vm) * 0.8):]))
                Km = oss / Vm_ss if abs(Vm_ss) > 0.05 else float("nan")
                fit_lines.append(
                    f"PWM={pwm:+d}: τ={tau*1000:.0f} ms, "
                    f"ω_ss={oss:+.3f} rad/s, "
                    f"K={Km:.3f} rad/s/V"
                )
            else:
                fit_lines.append(f"PWM={pwm:+d}: フィット失敗")

    ax_v.set_ylabel("V_motor = V1 − V2  [V]")
    ax_v.axhline(0, color="k", lw=0.5, ls="--")
    ax_v.grid(True)
    ax_v.legend(loc="upper right", fontsize=8)

    ax_w.set_ylabel("ω  [rad/s]")
    ax_w.set_xlabel("time  [s]")
    ax_w.axhline(0, color="k", lw=0.5, ls="--")
    ax_w.grid(True)
    ax_w.legend(loc="upper right", fontsize=8)

    if fit_lines:
        info = "\n".join(fit_lines)
        ax_w.text(
            0.02, 0.05, info,
            transform=ax_w.transAxes, fontsize=8, va="bottom",
            bbox=dict(boxstyle="round,pad=0.4", fc="lightyellow", alpha=0.9),
        )

    plt.tight_layout()
    plt.show()


def save_csv(runs, path):
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["run", "pwm", "t_ms", "V1", "V2", "omega"])
        for i, run in enumerate(runs):
            for t_ms, V1, V2, omega in (run["data"] or []):
                writer.writerow([i, run["pwm"], t_ms,
                                 f"{V1:.4f}", f"{V2:.4f}", f"{omega:.4f}"])
    print(f"保存: {path}")


def main():
    parser = argparse.ArgumentParser(description="Motor step response test")
    parser.add_argument("port", nargs="?", help="Serial port (e.g. COM3)")
    parser.add_argument("-n", "--runs", type=int, default=6,
                        help="測定回数 (default: 6)")
    args = parser.parse_args()

    port = select_port(args.port)
    ser  = serial.Serial(port, 115200, timeout=5.0)
    print(f"接続: {port}  115200 bps\n")
    time.sleep(1.0)
    ser.reset_input_buffer()

    # 起動メッセージ表示
    ser.timeout = 3.0
    while ser.in_waiting:
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if line:
            print(f"Pico: {line}")

    runs = []
    print(f"=== ステップ応答測定  {args.runs}ラン ===\n")
    print("  実測値: V1=ADC0(OUT1), V2=ADC1(OUT2), ω[rad/s]")
    print("  正値=CCW(FIN側), 負値=CW(RIN側)\n")

    for i in range(args.runs):
        print(f"--- ラン {i + 1}/{args.runs} ---")
        while True:
            try:
                s = input("  PWM値を入力 (-1023 to 1023): ").strip()
                v = int(s)
                if v == 0:
                    print("  0は不感帯内のため意味がありません。")
                    continue
                if -1023 <= v <= 1023:
                    break
                print("  範囲外です (-1023〜1023)。")
            except ValueError:
                print("  整数を入力してください。")
            except KeyboardInterrupt:
                print("\n中断。")
                ser.close()
                sys.exit(0)

        data = collect_run(ser, v)
        runs.append({"pwm": v, "data": data})

        # クールダウン: 次の入力前にPicoからの残りメッセージを消費
        time.sleep(0.5)
        ser.timeout = 1.0
        while ser.in_waiting:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line:
                print(f"  Pico: {line}")

    ser.close()

    # CSV保存
    ts  = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = f"step_resp_{ts}.csv"
    save_csv(runs, csv_path)

    # プロット
    print("\nグラフを描画します...")
    plot_results(runs)


if __name__ == "__main__":
    main()
