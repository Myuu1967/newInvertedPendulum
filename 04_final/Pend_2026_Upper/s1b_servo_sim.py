# 積分型サーボ系 S1（続き）: 機体の性質としての一定・ゆっくりした外乱を入れた摩擦入りの時間シミュ（fric_sim）で、∫θw と d̂ の補償を比べる（ビルド不要）
#   機体の性質: 一定の外乱 −0.17V（実機の d̂ 平均）、5s ごとの突っつき 0.3rad/s（fric_sim の既定）
#   場面 A: bal のずれ（測った傾き −0.3°）  場面 B: 傾きの推定のゆっくりしたずれ 0.1 + 0.2·sin(2πt/20s) [deg]（実機で 10s 毎に ±0.1〜0.3° 動いていた）
#   機体のばらつき: 共振 10.5 / 13.5Hz × b 0.7 / 1.0 / 1.2、40s
#   指標（10s 以降）: 車輪の平均（|最大|）、車輪の遅いずれ（0.15Hz 以下の RMS）、車輪 ±（0.2〜2Hz）、傾き σ、V 5〜10Hz、|ΔV|
# 使い方: python s1b_servo_sim.py
import numpy as np
from scipy import signal
import fric_sim as fs
import s1_servo as s1

D2R = np.pi / 180
PLANTS = [(fn, b) for fn in (10.5, 13.5) for b in (0.7, 1.0, 1.2)]
CANDS = [('今（d̂ 補償 τ3）', s1.K_NOW, 0.0, 1.0),
         ('今（補償なし）', s1.K_NOW, 0.0, 0.0),
         ('(b) qI0.1', np.array([19.106, 2.461, 0.149, 0.310]), 0.0310, 0.0),
         ('(b) qI1', np.array([20.112, 2.592, 0.233, 0.338]), 0.0980, 0.0)]
SCENES = [('A bal のずれ 0.3°', (0.3, 0.0, 20.0)), ('B 推定のずれ 0.1+0.2sin(20s)', (0.1, 0.2, 20.0))]
TEND = 40.0


def metrics(log, fell, t0=10.0):
    t, V, thw, st, thp = log.T
    m = t >= t0
    if fell or m.sum() < 1000:
        return None
    sl = signal.butter(2, 0.15, 'low', fs=1 / fs.T, output='sos')
    sw = signal.butter(2, [0.2, 2.0], 'band', fs=1 / fs.T, output='sos')
    sb = signal.butter(2, [5, 10], 'band', fs=1 / fs.T, output='sos')
    w = thw / D2R
    return dict(Wm=np.mean(w[m]), Wslow=np.sqrt(np.mean(signal.sosfiltfilt(sl, w)[m]**2)),
                Wpm=np.sqrt(2) * np.std(signal.sosfiltfilt(sw, w)[m]), P=np.std(thp[m]) / D2R,
                v7=np.sqrt(np.mean(signal.sosfiltfilt(sb, V)[m]**2)), dV=np.mean(np.abs(np.diff(V[m]))))


if __name__ == '__main__':
    for sname, bias in SCENES:
        print(f'===== 場面 {sname}（6 通りの 最小〜最大、車輪の平均は |最大|）', flush=True)
        for nm, K, kI, dc in CANDS:
            fs.K = K
            rs = []
            for fn, b in PLANTS:
                fs.FN = fn
                rs.append(metrics(*fs.sim('kf', b, kg=1.0, kf=s1.KF, dist=-0.17, tend=TEND, dc_g=dc, dc_tau=3.0,
                                          kI=kI, ang_bias=bias)))
            ok = [r for r in rs if r]
            nf = len(rs) - len(ok)
            rng = lambda k, f='.2f': f'{min(r[k] for r in ok):{f}}〜{max(r[k] for r in ok):{f}}' if ok else '—'
            wm = max(abs(r['Wm']) for r in ok) if ok else float('nan')
            print(f'  {nm:16s} 転倒 {nf}/6 | 車輪の平均 |最大| {wm:5.0f}° 遅いずれ {rng("Wslow", ".0f")}° ± {rng("Wpm", ".0f")}° | '
                  f'傾き σ {rng("P")}° | V7 {rng("v7")} | |ΔV| {rng("dV", ".3f")}', flush=True)
