"""Pend_2026_kf のログ（pend.py の CSV）で制御プログラムの動きを点検する（ビルド不要）

A1 制御則: V = sat(−kg·K·x·deg2rad + d) をログの P・Pd・W・Wd から再計算して比べる（K・V_LIMIT は motor.c / config.h から読む）
A2 周期:   t_ms の間隔・欠け・run の切り替わり
A3 センサ: Pd = Pdr の移動平均（pd_pts 点）、W = enc の移動平均、Wd = enc の 50ms 差分の移動平均（10ms 周期のログのみ厳密）
C1 PWM:   ログの V から右/左 FIN・RIN の PWM レベルを計算し、レジスタから読んだ値（rf,rr,lf,lr 列）と比べる

使い方: python check_log.py [CSV ...]   （省略時は data/ の全部）
"""
import re
import sys
import glob
import os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))


def fw_consts():
    src = open(os.path.join(HERE, "motor.c"), encoding="utf-8").read()
    k = re.search(r"float K\[4\]\s*=\s*\{([^}]*)\}", src).group(1)
    K = np.array([float(s.strip().rstrip("f")) for s in k.split(",")])
    cfg = open(os.path.join(HERE, "config.h"), encoding="utf-8").read()
    vlim = float(re.search(r"#define V_LIMIT\s+([\d.]+)", cfg).group(1))
    c = {k: float(v) for k, v in re.findall(r"#define (PWM_\w+)\s+([\d.]+)", cfg)}
    return K, vlim, c


def load(path):
    hdr = {}
    rows = []
    cols = None
    for line in open(path, encoding="utf-8", errors="replace"):
        line = line.strip()
        if not line:
            continue
        if line.startswith("#"):
            for k, v in re.findall(r"(\w+)=([\-\d.,]+)", line):
                hdr.setdefault(k, v)
            continue
        if line.startswith("t_ms"):
            cols = line.split(",")
            continue
        try:
            rows.append([float(x) for x in line.split(",")])
        except ValueError:
            pass
    n = len(cols)
    a = np.array([r for r in rows if len(r) == n])
    return hdr, {c: a[:, i] for i, c in enumerate(cols)}, len(rows) - len(a)


def ma(x, n):
    """ファームと同じ後ろ向きの移動平均（先頭 n−1 点は nan）"""
    out = np.full(len(x), np.nan)
    c = np.cumsum(np.insert(x, 0, 0.0))
    out[n - 1:] = (c[n:] - c[:-n]) / n
    return out


def stat(e):
    e = e[np.isfinite(e)]
    if len(e) == 0:
        return "-"
    return f"n={len(e)} 平均{np.mean(e):+.4f} RMS{np.sqrt(np.mean(e**2)):.4f} 最大|{np.max(np.abs(e)):.4f}|"


def check_pwm(d, c, hdr):
    """C1: ログの V から PWM レベル（右/左 FIN・RIN）を計算し、レジスタから読んだ値と比べる（左は lccw/lcw 倍、ヘッダになければ 1）"""
    V, on = d["V"], d["run"] > 0.5
    mx = int(c["PWM_MAX"])
    ccw, cw = on & (V > 0), on & (V < 0)
    brake = ~(ccw | cw)
    exp = {k: np.zeros(len(V)) for k in ("rf", "rr", "lf", "lr")}
    gain = {"R": (1.0, 1.0), "L": (float(hdr.get("lccw", 1)), float(hdr.get("lcw", 1)))}
    for side, f, r in (("R", "rf", "rr"), ("L", "lf", "lr")):
        g_ccw, g_cw = gain[side]
        p_ccw = np.minimum(np.floor(V * g_ccw * c["PWM_VOLT_SCALE_CCW"] + c[f"PWM_VOLT_OFFSET_{side}_CCW"]), mx)
        p_cw = np.minimum(np.floor(-V * g_cw * c["PWM_VOLT_SCALE_CW"] + c[f"PWM_VOLT_OFFSET_{side}_CW"]), mx)
        exp[f] = np.where(ccw, p_ccw, np.where(cw, 0, mx))
        exp[r] = np.where(cw, p_cw, np.where(ccw, 0, mx))
    print(f"C1 行数 CCW {ccw.sum()} / CW {cw.sum()} / ブレーキ {brake.sum()}（停止中 {np.sum(~on)}）、"
          f"飽和(1023) {np.sum(on & ~brake & ((d['rf'] >= mx) | (d['rr'] >= mx)))}")
    for k in ("rf", "rr", "lf", "lr"):
        e = d[k] - exp[k]
        n1 = np.sum(np.abs(e) > 1)   # V は %.3f で丸めているので ±1 は許す
        print(f"   {k}: 範囲 {d[k].min():.0f}〜{d[k].max():.0f}  差 0:{np.sum(e == 0)} ±1:{np.sum(np.abs(e) == 1)} それ以上:{n1}")
        for i in np.flatnonzero(np.abs(e) > 1)[:3]:
            print(f"      例 t={d['t_ms'][i]:.0f} V={V[i]} run={d['run'][i]:.0f} {k}={d[k][i]:.0f} 期待={exp[k][i]:.0f}")


def check(path, K, vlim, c):
    hdr, d, bad = load(path)
    name = os.path.basename(path)
    kg = float(hdr.get("kg", "1").split(",")[0])
    print(f"\n=== {name}  kg={kg} pd_ma={hdr.get('pd_ma', '?')} 行={len(d['t_ms'])} 壊れた行={bad}")
    t, run, V = d["t_ms"], d["run"], d["V"]
    on = run > 0.5

    # ---- A2: 周期 ----
    dt = np.diff(t)
    vals, cnt = np.unique(dt, return_counts=True)
    hist = " ".join(f"{v:g}ms×{c}" for v, c in zip(vals, cnt) if c > 0)
    sw = np.flatnonzero(np.diff(run) != 0)
    print(f"A2 間隔 平均{np.mean(dt):.3f}ms [{hist}]  15ms超={np.sum(dt > 15)}  逆行={np.sum(dt <= 0)}  run 切替 {len(sw)} 回")

    # ---- A1: 制御則 ----
    x = np.vstack([d["P"], d["Pd"], d["W"], d["Wd"]])
    u = -(K @ x) * np.pi / 180.0
    inj = d["d"] if "d" in d else np.zeros_like(V)
    Vc = np.clip(kg * u + inj, -vlim, vlim)
    Vc[~on] = 0.0
    # 丸めによる誤差の上限: P 0.005, Pd/W/Wd 0.05
    tol = kg * np.pi / 180 * (abs(K[0]) * 0.005 + (abs(K[1]) + abs(K[2]) + abs(K[3])) * 0.05) + 0.0005
    e = V - Vc
    sat = np.abs(V) >= vlim - 1e-3
    lin = on & ~sat
    print(f"A1 V−再計算 線形域 {stat(e[lin])}  (丸めの上限 {tol:.4f}V)")
    print(f"   許容超え {np.sum(np.abs(e[lin]) > tol)}/{np.sum(lin)}、飽和 {np.sum(on & sat)} 行（再計算も飽和 {np.sum(on & sat & (np.abs(Vc) >= vlim - 1e-3))}）、"
          f"停止中 V≠0 {np.sum(~on & (np.abs(V) > 0))}")
    if np.sum(lin) > 10:
        a = np.linalg.lstsq(u[lin][:, None], (V - inj)[lin], rcond=None)[0][0]
        print(f"   当てはめた倍率 {a:.4f}（ヘッダの kg {kg}）")
    big = np.flatnonzero(lin & (np.abs(e) > tol))
    for i in big[:5]:
        print(f"   例 t={t[i]:.0f} P={d['P'][i]} Pd={d['Pd'][i]} W={d['W'][i]} Wd={d['Wd'][i]} V={V[i]} 再計算={Vc[i]:.3f}")
    if "rf" in d:
        check_pwm(d, c, hdr)

    # ---- A3: センサ ----
    step = np.median(dt)
    if step < 9 or step > 11:
        print("A3 省略（ログ間隔が 10ms でない）")
        return
    # 厳密に比べられるのは 10ms 同期版（pd_pts あり、pd_ma/pd_pts=10ms）だけ。1ms 版はログが 10 周期に 1 回、
    # 10/12 の 10ms 版（間隔 10.67ms）は IMU と制御が非同期 → 参考値
    exact = "pd_pts" in hdr and abs(float(hdr.get("pd_ma", 0)) / float(hdr["pd_pts"]) - 10) < 0.5
    print(f"A3 {'（厳密: 10ms 同期版）' if exact else '（参考: 1ms 版または非同期版 → 移動平均・差分を 10ms 間隔で近似）'}")
    # 再開・切替の直後は移動平均の中身が違うので、run=1 が 10 行以上続いた後だけ使う
    k = np.zeros(len(on), int)
    for i in range(1, len(on)):
        k[i] = k[i - 1] + 1 if on[i] and on[i - 1] else 0
    use = k >= 12
    enc = d["enc"]
    Wm = ma(enc, 7)
    print(f"A3 W − MA7(enc)        {stat((d['W'] - Wm)[use])}  (enc はログ時の値、W は制御時の値 → 1 カウント 0.9° のずれはありうる)")
    wd_raw = np.full(len(enc), np.nan)
    wd_raw[5:] = (enc[5:] - enc[:-5]) / 0.05
    Wdm = ma(np.nan_to_num(wd_raw), 7)
    Wdm[:11] = np.nan
    print(f"A3 Wd − MA7(Δenc/50ms) {stat((d['Wd'] - Wdm)[use])}  (1 カウントで 18°/s ÷7 ≈ 2.6°/s の段)")
    if "Pdr" in d:
        n = int(hdr.get("pd_pts", "7"))
        Pdm = ma(d["Pdr"], n)
        print(f"A3 Pd − MA{n}(Pdr)       {stat((d['Pd'] - Pdm)[use])}  (丸め 0.05)")
    # P と Pd: dP/dt（中心差分）と Pd を比べる（相補フィルタの補正分だけずれる）
    dP = np.full(len(t), np.nan)
    dP[1:-1] = (d["P"][2:] - d["P"][:-2]) / ((t[2:] - t[:-2]) * 1e-3)
    m = use & np.isfinite(dP)
    if np.sum(m) > 10:
        c = np.corrcoef(dP[m], d["Pd"][m])[0, 1]
        g = np.linalg.lstsq(d["Pd"][m][:, None], dP[m], rcond=None)[0][0]
        print(f"A3 dP/dt と Pd: 相関 {c:.3f}  傾き {g:.3f}  差 {stat((dP - d['Pd'])[m])}")


def main():
    K, vlim, c = fw_consts()
    print(f"ファームの K = {K}  V_LIMIT = {vlim}")
    files = sys.argv[1:] or sorted(glob.glob(os.path.join(HERE, "data", "pend_*.csv")))
    for f in files:
        check(f, K, vlim, c)


if __name__ == "__main__":
    main()
