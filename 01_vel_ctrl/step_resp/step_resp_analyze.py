#!/usr/bin/env python3
"""
step_resp_analyze.py  -  ステップ応答CSVの再解析・グラフ描画

解析方法:
  ω_ss    : 2〜4秒の安定域平均
  V_motor : 2〜4秒の安定域平均 (V1 - V2)
  τ       : ω が 63.2% × ω_ss に初めて達した時刻 (物理定義)
  K       : ω_ss / V_motor_ss  [rad/s/V]

Usage:
    python step_resp_analyze.py <csvfile>
    python step_resp_analyze.py          # カレントディレクトリの最新CSVを自動選択
"""

import sys
import glob
import os
import argparse

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt


STABLE_T_MIN = 2.0   # 安定域の開始時刻 [s]
STABLE_T_MAX = 4.0   # 安定域の終了時刻 [s]


def load_csv(path):
    df = pd.read_csv(path)
    # 列: run, pwm, t_ms, V1, V2, omega
    df["t_s"]   = df["t_ms"] / 1000.0
    df["V_motor"] = df["V1"] - df["V2"]
    return df


def analyze_run(df_run):
    """1ランのデータから τ, ω_ss, V_motor_ss, K を計算する。"""
    t_s   = df_run["t_s"].values
    omega = df_run["omega"].values
    Vm    = df_run["V_motor"].values

    # ---- 安定域平均 (2〜4秒) ----
    mask = (t_s >= STABLE_T_MIN) & (t_s <= STABLE_T_MAX)
    if mask.sum() < 5:
        # 安定域が短い場合は最後の20%で代用
        mask = np.zeros(len(t_s), dtype=bool)
        mask[int(len(t_s) * 0.8):] = True

    omega_ss = float(np.mean(omega[mask]))
    Vm_ss    = float(np.mean(Vm[mask]))
    K        = omega_ss / Vm_ss if abs(Vm_ss) > 0.05 else float("nan")

    # ---- 63.2% 到達時刻 ----
    threshold = 0.632 * omega_ss
    if omega_ss > 0:
        cross = np.where(omega >= threshold)[0]
    else:
        cross = np.where(omega <= threshold)[0]

    tau_s = float(t_s[cross[0]]) if len(cross) > 0 else float("nan")

    return {
        "omega_ss": omega_ss,
        "Vm_ss":    Vm_ss,
        "K":        K,
        "tau_s":    tau_s,
        "tau_ms":   tau_s * 1000 if not np.isnan(tau_s) else float("nan"),
    }


def plot(df, results):
    runs    = sorted(df["run"].unique())
    n_runs  = len(runs)
    colors  = plt.cm.tab10(np.linspace(0, 0.9, n_runs))

    fig, (ax_v, ax_w) = plt.subplots(2, 1, figsize=(13, 8), sharex=True)
    fig.suptitle("Right Motor Step Response  [re-analyzed]", fontsize=13)

    annot_lines = []

    for idx, run_id in enumerate(runs):
        df_run = df[df["run"] == run_id]
        pwm    = int(df_run["pwm"].iloc[0])
        t_s    = df_run["t_s"].values
        omega  = df_run["omega"].values
        Vm     = df_run["V_motor"].values
        col    = colors[idx]
        lbl    = f"PWM={pwm:+d}"
        res    = results[run_id]

        # ---- 電圧プロット ----
        ax_v.plot(t_s, Vm, color=col, lw=1.2, label=lbl)

        # ---- 角速度プロット ----
        ax_w.plot(t_s, omega, color=col, lw=1.2, alpha=0.8, label=lbl)

        # ---- ω_ss 水平線 ----
        ax_w.axhline(res["omega_ss"], color=col, lw=0.8, ls=":", alpha=0.6)

        # ---- 63.2% ライン ----
        if not np.isnan(res["tau_s"]):
            ax_w.axvline(res["tau_s"], color=col, lw=0.8, ls="--", alpha=0.5)

        # ---- 参考: 指数曲線 ω_ss×(1−exp(−t/τ)) ----
        if not np.isnan(res["tau_s"]) and res["tau_s"] > 0:
            tc = np.linspace(0, t_s[-1], 500)
            oc = res["omega_ss"] * (1.0 - np.exp(-tc / res["tau_s"]))
            ax_w.plot(tc, oc, color=col, lw=2.0, ls="--", alpha=0.7)

        # ---- 63.2%点マーカー ----
        if not np.isnan(res["tau_s"]):
            omega_63 = 0.632 * res["omega_ss"]
            ax_w.plot(res["tau_s"], omega_63, "o", color=col, ms=6, zorder=5)

        # ---- 注釈テキスト ----
        K_str  = f"{res['K']:.3f}" if not np.isnan(res["K"])    else "N/A"
        tau_str = f"{res['tau_ms']:.0f}" if not np.isnan(res["tau_ms"]) else "N/A"
        annot_lines.append(
            f"PWM={pwm:+d}: τ={tau_str} ms,  "
            f"ω_ss={res['omega_ss']:+.3f} rad/s,  "
            f"K={K_str} rad/s/V,  "
            f"V_motor={res['Vm_ss']:+.3f} V"
        )

    ax_v.set_ylabel("V_motor = V1 − V2  [V]")
    ax_v.axhline(0, color="k", lw=0.5, ls="--")
    ax_v.grid(True)
    ax_v.legend(loc="upper right", fontsize=8)

    ax_w.set_ylabel("ω  [rad/s]")
    ax_w.set_xlabel("time  [s]")
    ax_w.axhline(0, color="k", lw=0.5, ls="--")
    # 安定域の帯
    ax_w.axvspan(STABLE_T_MIN, STABLE_T_MAX, alpha=0.06, color="gray",
                 label=f"安定域 ({STABLE_T_MIN}〜{STABLE_T_MAX}s)")
    ax_w.grid(True)
    ax_w.legend(loc="upper right", fontsize=8)

    if annot_lines:
        info = "\n".join(annot_lines)
        ax_w.text(
            0.02, 0.04, info,
            transform=ax_w.transAxes, fontsize=8, va="bottom",
            bbox=dict(boxstyle="round,pad=0.4", fc="lightyellow", alpha=0.92),
        )

    plt.tight_layout()
    plt.show()


def print_summary(results, runs):
    print("\n=== 解析結果 ===")
    print(f"{'PWM':>6}  {'τ [ms]':>8}  {'ω_ss [rad/s]':>14}  {'V_motor [V]':>12}  {'K [rad/s/V]':>12}")
    print("-" * 62)
    for run_id in runs:
        res = results[run_id]
        tau_str = f"{res['tau_ms']:.0f}" if not np.isnan(res["tau_ms"]) else "  N/A"
        K_str   = f"{res['K']:.3f}"      if not np.isnan(res["K"])      else "   N/A"
        print(f"{res['pwm']:>+6}  {tau_str:>8}  {res['omega_ss']:>+14.3f}"
              f"  {res['Vm_ss']:>+12.3f}  {K_str:>12}")


def main():
    parser = argparse.ArgumentParser(description="Step response CSV analyzer")
    parser.add_argument("csv", nargs="?", help="CSVファイルパス")
    args = parser.parse_args()

    if args.csv:
        csv_path = args.csv
    else:
        files = sorted(glob.glob("step_resp_*.csv"), key=os.path.getmtime, reverse=True)
        if not files:
            print("エラー: step_resp_*.csv が見つかりません。")
            sys.exit(1)
        csv_path = files[0]
        print(f"自動選択: {csv_path}")

    df = load_csv(csv_path)
    runs = sorted(df["run"].unique())

    results = {}
    for run_id in runs:
        df_run = df[df["run"] == run_id].copy()
        res = analyze_run(df_run)
        res["pwm"] = int(df_run["pwm"].iloc[0])
        results[run_id] = res

    print_summary(results, runs)
    plot(df, results)


if __name__ == "__main__":
    main()
