#!/usr/bin/env python3
"""
gimbal_eval.py  -  gimbal の prof ラン（内部の目標プロファイル）の評価・比較

使い方: python gimbal_eval.py                    （data/ の最新 CSV）
       python gimbal_eval.py data/a.csv data/b.csv   （複数を並べて比較）
       python gimbal_eval.py --sim ...           （gimbal_config.txt のゲインでのシミュ予測も表示）

プロファイル（gimbal.c prof=1〜4、prof=5 は 1〜4 を順に）ごとに:
  RMS / 最大  : 誤差 ref − enc [deg]（enc はエンコーダの生の角度、0.9°刻み → 量子化だけで RMS 約0.26°）
  遅れ        : 誤差 ≈ 遅れ × 目標速度 として最小二乗で求めた遅れ [ms]（正 = 車輪が遅れる）
  保持        : 目標が止まって 0.3s 以降の誤差 RMS [deg]（ランプの保持区間）
  |ΔV|        : 右の電圧の 10ms 毎の変化の平均 [V]（ガタつき）
  VL−V CW/CCW : 動いているときの左と右の電圧差の平均 [V]（左の補償の目安）
  sf          : 静止摩擦補償が入っていた時間の割合 [%]
KF の比較（ログ 18・19 列目がある CSV、Step 1: KF-A 対称摩擦 / KF-B 向き別摩擦）:
  イノベーション RMS（Pico が prof 終了時に #INNOV で出す、seg 毎）: エンコーダと1ms予測の差 [deg]、小さいほどモデルが合う
  d̂ の向き別平均: ω̂ が CCW/CW の低速（1〜15°/s）・速い（>30°/s）区間。摩擦モデルが合えば向きによらず同じ値になる
"""

import os
import sys
import glob
import numpy as np

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
DATA_DIR = os.path.join(SCRIPT_DIR, "data")
sys.path.insert(0, SCRIPT_DIR)
from gimbal_design import PROF_NAME, PROF_LEN, sim, Q_ENC  # noqa: E402
from gimbal import load_config  # noqa: E402

NCOL = 19


def load(fname, innov=None):
    """innov に dict を渡すと #INNOV 行を {seg: (A, B)} で入れる"""
    rows, cfg = [], ""
    with open(fname, encoding="utf-8") as f:
        for line in f:
            if line.startswith("# ctrl="):
                cfg = line.strip()
            elif line.startswith("#INNOV") and innov is not None:
                kv = dict(x.split("=") for x in line.split()[1:])
                innov[int(kv["seg"])] = (float(kv["A"]), float(kv["B"]))
            elif line[:1].isdigit():
                try:
                    r = [float(v) for v in line.split(",")]
                except ValueError:
                    continue
                if len(r) in (17, NCOL):
                    rows.append(r + [np.nan] * (NCOL - len(r)))   # 17列（KF-B なし）も読む
    return np.array(rows), cfg


def kf_compare(fname):
    """KF-A / KF-B の d̂ 向き別平均とイノベーション RMS を1行で返す（KF-B の列がなければ None）"""
    innov = {}
    d, _ = load(fname, innov)
    if len(d) == 0 or np.all(np.isnan(d[:, 18])):
        return None
    r = d[d[:, 7] > 0.5]
    out = []
    for name, wc, dc in (("A", 10, 11), ("B", 17, 18)):
        w, dh = r[:, wc], r[:, dc]
        m = [(w >= 1) & (w < 15), (w <= -1) & (w > -15), w > 30, w < -30]
        v = [np.mean(dh[k]) if k.any() else np.nan for k in m]
        out.append(f"{name}: 低速 {v[0]:+.3f}/{v[1]:+.3f}  速い {v[2]:+.3f}/{v[3]:+.3f}")
    inn = "  ".join(f"seg{k} {a:.3f}/{b:.3f}" for k, (a, b) in sorted(innov.items()))
    return "  |  ".join(out) + ("\n      イノベーション RMS A/B [deg]: " + inn if inn else "")


def metrics(t, ref, enc, V, VL=None, sf=None):
    """t [s], ref/enc [deg], V/VL [V]（10ms 毎）"""
    e = ref - enc
    w = np.gradient(ref, t)
    m = {"rms": np.sqrt(np.mean(e ** 2)), "max": np.max(np.abs(e))}
    ww = np.sum(w * w)
    m["lag"] = 1000 * np.sum(e * w) / ww if ww > 0 else np.nan
    # 保持: |w| が小さい区間で、止まってから 0.3s 以降
    still = np.abs(w) < 1e-3
    since = np.zeros(len(t))
    for i in range(1, len(t)):
        since[i] = since[i - 1] + (t[i] - t[i - 1]) if still[i] else 0.0
    hold = still & (since >= 0.3)
    m["hold"] = np.sqrt(np.mean(e[hold] ** 2)) if hold.sum() > 10 else np.nan
    m["dV"] = np.mean(np.abs(np.diff(V)))
    if VL is not None:
        cw, ccw = w < -1, w > 1
        m["dl_cw"] = np.mean(VL[cw] - V[cw]) if cw.any() else np.nan
        m["dl_ccw"] = np.mean(VL[ccw] - V[ccw]) if ccw.any() else np.nan
    if sf is not None:
        m["sf"] = 100 * np.mean(sf != 0)
    return m


def fmt(m):
    s = (f"{m['rms']:5.2f} {m['max']:5.1f} {m['lag']:6.0f} "
         + (f"{m['hold']:5.2f}" if not np.isnan(m['hold']) else "    —")
         + f" {m['dV']:6.3f}")
    if "dl_cw" in m:
        s += f"  {m['dl_cw']:+5.2f}/{m['dl_ccw']:+5.2f}  {m['sf']:4.1f}"
    return s


def eval_file(fname):
    d, cfg = load(fname)
    out = {}
    if len(d) == 0:
        return out, cfg
    run = d[:, 7] > 0.5
    for p in range(1, 5):
        sel = run & (d[:, 16] == p)
        if sel.sum() < 20:
            continue
        r = d[sel]
        t = r[:, 0] / 1000.0
        out[p] = metrics(t, r[:, 5], r[:, 15], r[:, 6], r[:, 13], r[:, 14])
    return out, cfg


def eval_sim():
    c = {k: float(v) for k, v in (x.split("=") for x in load_config())}
    K = np.array([c.get("k1", 7.40), c.get("k2", 0.427), c.get("kI", 12.0)])
    # モデルの摩擦は動 0.30 / 静 0.45 V（オフセット込み）、ファームの補償はオフセット（約0.06V）を除いた値
    fc = 0.5 * (c.get("fr_ccw", 0.2) + c.get("fr_cw", 0.1)) + 0.06
    sf = c.get("sr", 0.15)
    sn = int(c.get("sn", 2))
    ka = c.get("ka", 0.0)
    wfc = np.radians(c.get("wfc", 2.0))
    out = {}
    for p in range(1, 5):
        log = sim(("sic", K, fc, sf, sn, ka, wfc), f"prof{p}", Tend=PROF_LEN[p], imu_ms=2, ma=7,
                  return_log=True, direct=True)[::10]
        t = log[:, 0]
        ref = np.degrees(log[:, 1])
        enc = np.degrees(np.floor(log[:, 2] / Q_ENC) * Q_ENC)
        out[p] = metrics(t, ref, enc, log[:, 3])
    return out, f"sim k={K.round(3).tolist()} fc={fc:.2f}（左右平均＋オフセット） sf={sf:.2f} sn={sn} ka={ka:g} wfc={np.degrees(wfc):g}"


def main():
    files = [a for a in sys.argv[1:] if not a.startswith("--")]
    if not files:
        cands = sorted(glob.glob(os.path.join(DATA_DIR, "gimbal_*.csv")), key=os.path.getmtime)
        files = cands[-1:]
    results = [(os.path.basename(f)[7:-4], *eval_file(f)) for f in files]
    if "--sim" in sys.argv:
        res, cfg = eval_sim()
        results.append(("シミュ", res, cfg))

    for name, res, cfg in results:
        print(f"[{name}] {cfg}")
    head = f"{'':22s}{'':16s}  RMS   最大   遅れms  保持  |ΔV|    VL−V CW/CCW   sf%"
    for p in range(1, 5):
        print(f"\n--- prof{p} {PROF_NAME[p]} ---")
        print(head)
        for name, res, _ in results:
            if p in res:
                print(f"  {name:20s}{'':16s}{fmt(res[p])}")
            else:
                print(f"  {name:20s}{'':16s}（データなし）")

    kf = [(os.path.basename(f)[7:-4], kf_compare(f)) for f in files]
    if any(v for _, v in kf):
        print("\n--- KF-A（対称摩擦）/ KF-B（向き別摩擦）: d̂ の向き別平均 CCW/CW [V] ---")
        for name, v in kf:
            if v:
                print(f"  {name}  {v}")


if __name__ == "__main__":
    main()
