#!/usr/bin/env python3
"""
pend.py  -  Pend_2026（倒立振子本体）の表示・設定送信・記録

設定: pend_config.txt の key=value 行（log, bal, kg, pd_ma, inj_a, lccw, lcw）を、接続直後と Pico の制御開始時に自動送信
キーを押すだけで送信（Enter 不要）:
  c = 設定ファイルを読み直して再送信   + / - = 釣り合い角 balance を 0.5° ずつ変更   q = 終了
  s = 正弦波の掃引（3〜15Hz 各4秒、振幅 inj_a）の開始 / 停止
  k = 制御に使う状態の切り替え（kf=0 今の処理 ⇔ kf=1 全体 KF）。設定ファイルに kf=X を書けば c・制御開始のときにも送る
自動の掃引: 設定の sweep_auto=N（秒、0 で手動）と sweep_amps=0.5,1.0（pend.py だけが使い Pico には送らない）があると、
  制御開始の N 秒後に振幅ごとに掃引を続けて行い、全部終わるか転倒したら自動で終了（保存・sweep_analyze の結果表示・グラフ）
表示: Pico の 0.5s 毎の行（P= … bal=）を1行で上書き。# で始まる行（開始・転倒・設定）は改行して表示
ログ: log=1 で Pico が 10ms 毎に CSV（t_ms,P,Pd,W,Wd,enc,V,run,d,fi,Pdr）を出す（d=足した正弦波 [V], fi=その周波数 [Hz], Pdr=ジャイロの生の値 [deg/s]）＋ rf,rr,lf,lr（PWM レベル）
  ＋ Ph,Wh,Pdh,Wdh,dh（全体 KF の推定）, Pa（加速度の角度）, kc（制御に使った状態 0/1） → 表示せず保存
終了時（q または USB を抜く）: log=0 を送り、data/pend_YYYYMMDD_HHMMSS.txt（全行）と .csv（ログ）を保存してグラフ

使い方: python pend.py COM9                      （グラフなし: --noplot）
       python pend.py --plot data/pend_xxx.csv   （保存済み CSV のグラフだけ）
"""

import os
import sys
import time
import msvcrt
import threading
from datetime import datetime

import serial

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(SCRIPT_DIR, "data")
CONFIG_FILE = os.path.join(SCRIPT_DIR, "pend_config.txt")
HEADER = "t_ms,P,Pd,W,Wd,enc,V,run,d,fi,Pdr,rf,rr,lf,lr,Ph,Wh,Pdh,Wdh,dh,Pa,kc"
NCOL = 22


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
                except ValueError:
                    continue
                if len(r) in (8, 11, 15, 21, NCOL):   # 8 列 = 正弦波・11 列 = PWM レベル・15 列 = KF・21 列 = kc を足す前の形式
                    rows.append(r + [0.0] * (NCOL - len(r)))
                    if len(r) < 21:
                        rows[-1][15:21] = [float("nan")] * 6   # KF の列なし
    if not rows:
        print("データなし")
        return
    d = np.array(rows)
    t = (d[:, 0] - d[0, 0]) / 1000.0
    run = d[:, 7] > 0.5
    if run.sum() > 50:
        P, V = d[run, 1], d[run, 6]
        Pz = P - P.mean()
        spec = np.abs(np.fft.rfft(Pz * np.hanning(len(Pz))))
        fr = np.fft.rfftfreq(len(Pz), np.mean(np.diff(t[run])))
        k = np.argmax(spec[1:]) + 1
        kc = d[run, 21] > 0.5
        print(f"制御中 {run.sum() * 0.01:.1f}s（うち kf=1 {kc.sum() * 0.01:.1f}s）: P 平均 {P.mean():+.2f}° σ {P.std():.2f}°  揺れの主な周波数 {fr[k]:.2f}Hz（周期 {1 / fr[k]:.2f}s）  "
              f"V σ {V.std():.2f}V  |ΔV| {np.mean(np.abs(np.diff(V))):.3f}V  |V|<0.3V の割合 {100 * np.mean(np.abs(V) < 0.3):.0f}%  車輪 enc {d[run, 5].min():.0f}〜{d[run, 5].max():.0f}°")
    fig, ax = plt.subplots(5, 1, sharex=True, figsize=(10, 11))
    ax[0].plot(t, d[:, 1], label="傾き P−balance（今の処理）")
    ax[0].plot(t, d[:, 15], lw=0.8, label="KF Ph")
    ax[0].set_ylabel("[deg]")
    ax[1].plot(t, d[:, 2], label="傾きの角速度 Pd（今の処理）")
    ax[1].plot(t, d[:, 17], lw=0.8, label="KF Pdh")
    ax[1].set_ylabel("[deg/s]")
    ax[2].plot(t, d[:, 4], label="車輪の角速度 Wd（今の処理）")
    ax[2].plot(t, d[:, 18], lw=0.8, label="KF Wdh")
    ax[2].set_ylabel("[deg/s]")
    ax[3].plot(t, d[:, 5], label="車輪 enc（生）")
    ax[3].plot(t, d[:, 3], label="車輪 W（今の処理）", lw=0.8)
    ax[3].set_ylabel("[deg]")
    ax[4].plot(t, d[:, 6], color="C3", label="電圧 V")
    if np.any(d[:, 9] > 0):
        ax[4].plot(t, d[:, 8], color="C2", lw=0.8, label="足した正弦波 d")
    ax[4].plot(t, d[:, 19], color="C0", lw=0.8, label="KF の外乱 dh")
    ax[4].plot(t, d[:, 7], color="k", lw=0.6, label="run")
    ax[4].set_ylabel("[V]"); ax[4].set_xlabel("時間 [s]")
    on = d[:, 21] > 0.5   # kf=1（制御に KF を使った）区間に色
    for a in ax:
        a.legend(loc="upper right", fontsize=8); a.grid()
        if on.any():
            a.fill_between(t, 0, 1, where=on, color="C0", alpha=0.08, transform=a.get_xaxis_transform(), linewidth=0)
    ax[0].set_title(os.path.basename(fname) + ("（青い帯 = kf=1）" if on.any() else ""))
    plt.tight_layout()
    plt.show()


def load_config():
    """pend_config.txt の key=value 行をコマンド文字列のリストで返す（# 以降はコメント）"""
    cmds = []
    try:
        with open(CONFIG_FILE, encoding="utf-8") as f:
            for line in f:
                line = line.split("#")[0].strip()
                if "=" in line:
                    k, v = [x.strip() for x in line.split("=", 1)]
                    if k not in LOCAL_KEYS:
                        cmds.append(f"{k}={float(v)}")
    except FileNotFoundError:
        print(f"[config] {CONFIG_FILE} がありません（Pico の初期値のまま）")
    return cmds


LOCAL_KEYS = ("sweep_auto", "sweep_amps")   # pend.py だけが使う設定（Pico には送らない）


def load_auto():
    """自動の掃引の設定: (開始までの秒数, 振幅のリスト)。sweep_auto が 0 か無ければ (0, [])"""
    delay, amps = 0.0, []
    try:
        with open(CONFIG_FILE, encoding="utf-8") as f:
            for line in f:
                line = line.split("#")[0].strip()
                if line.startswith("sweep_auto="):
                    delay = float(line.split("=", 1)[1])
                elif line.startswith("sweep_amps="):
                    amps = [float(a) for a in line.split("=", 1)[1].split(",") if a.strip()]
    except (FileNotFoundError, ValueError):
        pass
    return (delay, amps) if delay > 0 and amps else (0.0, [])


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if "--plot" in sys.argv:
        plot_csv(args[0])
        return
    port = args[0] if args else "COM9"
    ser = serial.Serial(port, 115200, timeout=0.5)
    print(f"接続: {port}   キー: c=設定ファイル再送信  +/-=balance ±0.5°  s=正弦波の掃引 開始/停止  k=kf 0⇔1  q=終了")
    stop = threading.Event()
    lock = threading.Lock()
    lines = []
    csv_rows = []
    bal = [None]   # Pico の今の balance（表示の bal= / # balance= から）
    kg = [None]    # Pico の今の K 倍率（# kg= から）
    pdma = [None]  # Pico の今の Pd の移動平均の時間幅 [ms] と点数（# pd_ma= から）
    inja = [None]  # Pico の今の正弦波の振幅 [V]（# inj_a= から）
    lgain = {}     # Pico の今の左モーターの倍率（# lccw= / # lcw= から）
    kfc = [None]   # Pico の今の制御に使う状態 0/1（# kf= / 表示の kf= から）
    sweeping = [False]
    auto_delay, auto_amps = load_auto()
    auto_t = [None]                  # 次の掃引を始める時刻（制御開始で設定）
    auto_i = [0]                     # 次に使う振幅の番号
    sweep_end = threading.Event()    # Pico の「# inj f=0.0」（掃引の終わり）
    fell = threading.Event()
    if auto_amps:
        print(f"[自動] 制御開始の {auto_delay:.0f} 秒後に掃引（振幅 {', '.join(f'{a}' for a in auto_amps)} V）、終わったら自動で終了")

    def send(cmds):
        for c in cmds:
            ser.write((c + "\n").encode())
        with lock:
            print("\r" + " " * 100 + "\r" + "[送信] " + "  ".join(cmds))
            lines.append(f"{datetime.now():%H:%M:%S.%f}"[:-3] + " [送信] " + "  ".join(cmds))

    def reader():
        while not stop.is_set():
            try:
                raw = ser.readline()
            except Exception:
                break
            if not raw:
                continue
            line = raw.decode("utf-8", errors="replace").rstrip()
            if line[:1].isdigit():   # 10ms ログ（表示しない）
                csv_rows.append(line)
                continue
            for key in ("bal=", "balance="):
                if key in line:
                    try:
                        bal[0] = float(line.split(key)[1].split()[0])
                    except ValueError:
                        pass
            if " kf=" in line or line.startswith("# kf="):
                try:
                    kfc[0] = int(line.split("kf=")[1].split()[0])
                except (ValueError, IndexError):
                    pass
            if line.startswith("# kg="):
                try:
                    kg[0] = float(line[5:].split()[0])
                except ValueError:
                    pass
            if line.startswith("# pd_ma="):
                try:
                    pdma[0] = (int(line[8:].split()[0]), int(line.split("(")[1].split()[0]))
                except (ValueError, IndexError):
                    pass
            for key in ("lccw", "lcw"):
                if line.startswith(f"# {key}="):
                    try:
                        lgain[key] = float(line.split("=")[1].split()[0])
                    except ValueError:
                        pass
            if line.startswith("# inj_a="):
                try:
                    inja[0] = float(line[8:].split()[0])
                except ValueError:
                    pass
            if line.startswith("# inj f=0.0") or line.startswith("# FALL"):
                sweeping[0] = False
            if line.startswith("# inj f=0.0"):
                sweep_end.set()
            if line.startswith("# FALL"):
                fell.set()
            with lock:
                lines.append(f"{datetime.now():%H:%M:%S.%f}"[:-3] + " " + line)
                if line.startswith("#"):
                    print("\r" + " " * 100 + "\r" + line)
                else:
                    print("\r" + line.ljust(100), end="", flush=True)
            if line.startswith("# balance=") and "USB" in line:   # Pico の制御開始 → 設定を送る
                send(load_config())
                if auto_amps and auto_i[0] == 0:
                    auto_t[0] = time.time() + auto_delay

    th = threading.Thread(target=reader, daemon=True)
    th.start()
    send(load_config())
    try:
        while th.is_alive():   # USB が抜けたら受信スレッドが終わる → 保存して終了
            # 自動の掃引: 時刻が来たら次の振幅で開始、終わったら次へ、全部終わるか転倒したら終了
            if auto_amps:
                if fell.is_set() and auto_i[0] > 0:
                    print("\r[自動] 掃引中に転倒 → 終了")
                    break
                if auto_t[0] is not None and time.time() >= auto_t[0]:
                    auto_t[0] = None
                    sweep_end.clear()
                    fell.clear()
                    send([f"inj_a={auto_amps[auto_i[0]]}", "sweep=1"])
                    auto_i[0] += 1
                elif auto_t[0] is None and auto_i[0] > 0 and sweep_end.is_set():
                    sweep_end.clear()
                    if auto_i[0] >= len(auto_amps):
                        print("\r[自動] 掃引が全部終わった → 終了")
                        time.sleep(0.3)
                        break
                    auto_t[0] = time.time() + 1.0
            if msvcrt.kbhit():
                ch = msvcrt.getwch().lower()
                if ch == "q":
                    break
                if ch == "c":
                    send(load_config())
                elif ch == "s":
                    sweeping[0] = not sweeping[0]
                    send([f"sweep={1 if sweeping[0] else 0}"])
                elif ch == "k":
                    send([f"kf={0 if kfc[0] == 1 else 1}"])
                elif ch in ("+", "-"):
                    if bal[0] is None:
                        print("\r[balance がまだ不明: Pico の表示を待ってください]")
                    else:
                        send([f"bal={bal[0] + (0.5 if ch == '+' else -0.5):.2f}"])
            time.sleep(0.02)
    except (KeyboardInterrupt, serial.SerialException):
        pass
    try:   # ログを止める（USB を抜いた後なら送れなくてよい）
        ser.write(b"log=0\n")
        time.sleep(0.2)
    except serial.SerialException:
        pass
    stop.set()
    try:
        ser.close()
    except serial.SerialException:
        pass
    print()
    stamp = f"{datetime.now():%Y%m%d_%H%M%S}"
    os.makedirs(DATA_DIR, exist_ok=True)
    if lines:
        fname = os.path.join(DATA_DIR, f"pend_{stamp}.txt")
        with open(fname, "w", encoding="utf-8") as f:
            f.write("\n".join(lines) + "\n")
        print(f"保存: {fname}")
    if csv_rows:
        fname = os.path.join(DATA_DIR, f"pend_{stamp}.csv")
        with open(fname, "w", encoding="utf-8") as f:
            f.write("# bal=" + (f"{bal[0]:.2f}" if bal[0] is not None else "?")
                    + " kg=" + (f"{kg[0]:.2f}" if kg[0] is not None else "?")
                    + (f" pd_ma={pdma[0][0]} pd_pts={pdma[0][1]}" if pdma[0] is not None else " pd_ma=?")
                    + " inj_a=" + (f"{inja[0]:.2f}" if inja[0] is not None else "?")
                    + "".join(f" {k}={v:.3f}" for k, v in lgain.items())
                    + (" sweep_amps=" + ",".join(f"{a}" for a in auto_amps[:auto_i[0]]) if auto_i[0] else "") + "\n")
            f.write(HEADER + "\n" + "\n".join(csv_rows) + "\n")
        print(f"保存: {fname}（{len(csv_rows)} 行）")
        if any(r.split(",")[9:10] not in ([], ["0.0"]) for r in csv_rows):   # 掃引あり → 周波数応答を表示
            import sweep_analyze
            sweep_analyze.analyze(f"pend_{stamp}")
        if "--noplot" not in sys.argv:
            plot_csv(fname)


if __name__ == "__main__":
    main()
