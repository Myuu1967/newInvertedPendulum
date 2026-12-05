# LQR 再設計 C3: 飽和・摩擦入りの時間シミュ（fric_sim）で 今 kg0.7 / 候補 A / 候補 B を比べる（ビルド不要）
#   機体のばらつき: 共振 fn 10.5 / 13.5Hz × b 0.7 / 1.0 / 1.2、一定の外乱 −0.17V（実機の d̂ 平均）
#   場面 1: 5s ごとに押す（0.3rad/s）20s、d̂ の補償 dc_g 0 / 1（A2: 補償で 1Hz の揺れが増えるか）
#   場面 2: 強い押し（5s に 1 回、0.6〜2.0rad/s）で倒れない最大、dc_g=1
#   場面 3: 初期の傾き 3° / 6° から、dc_g=1
#   指標: 転倒、V 5〜10Hz RMS、車輪の 0.2〜2Hz の振幅（±）、P σ、車輪が止まっている割合、|ΔV|、V 飽和の割合
# 使い方: python c3_sim.py
import numpy as np
from scipy import signal
import fric_sim as fs
import pend_kf as pk
import c2_design as c2

KF = c2.KF
CANDS = [('今 kg0.7', c2.K_NOW),
         ('A', np.array([17.2944, 2.1964, 0.0983, 0.2985])),
         ('B', np.array([11.7516, 0.8941, 0.1499, 0.0650]))]
PLANTS = [(fn, b) for fn in (10.5, 13.5) for b in (0.7, 1.0, 1.2)]
DIST = -0.17
D2R = np.pi / 180


def run(K, fn, b, **kw):
    fs.K = K; fs.FN = fn
    return fs.sim('kf', b, kg=1.0, kf=KF, dist=DIST, **kw)


def metrics(log, fell, t0=2.0):
    t, V, thw, st, thp = log.T
    m = t >= t0
    if m.sum() < 2000:
        return dict(fell=fell, tf=t[-1])
    sb = signal.butter(2, [5, 10], 'band', fs=1 / fs.T, output='sos')
    sw = signal.butter(2, [0.2, 2.0], 'band', fs=1 / fs.T, output='sos')
    return dict(fell=fell, tf=t[-1], v7=np.sqrt(np.mean(signal.sosfiltfilt(sb, V)[m]**2)),
                W=np.sqrt(2) * np.std(signal.sosfiltfilt(sw, thw)[m]) / D2R, Wm=np.mean(thw[m]) / D2R,
                P=np.std(thp[m]) / D2R, stuck=100 * st[m].mean(), dV=np.mean(np.abs(np.diff(V[m]))),
                sat=100 * np.mean(np.abs(V[m]) >= 4.59))


if __name__ == '__main__':
    print('===== 場面 1: 5s ごとに押す 0.3rad/s、20s（値は 6 通りの 最小〜最大）')
    for dc in (1.0, 0.0):
        for nm, K in CANDS:
            rs = [metrics(*run(K, fn, b, tend=20.0, dc_g=dc)) for fn, b in PLANTS]
            nf = sum(r['fell'] for r in rs); ok = [r for r in rs if not r['fell']]
            rng = lambda k, f='.2f': f'{min(r[k] for r in ok):{f}}〜{max(r[k] for r in ok):{f}}' if ok else '—'
            print(f'dc_g={dc:.0f} {nm:8s} 転倒 {nf}/6 | V7 {rng("v7")} | 車輪± {rng("W", ".1f")}° 平均 {rng("Wm", ".0f")}° | '
                  f'Pσ {rng("P")} | 止まり {rng("stuck", ".0f")}% | |ΔV| {rng("dV", ".3f")} | 飽和 {rng("sat", ".1f")}%')
    print('\n===== 場面 2: 強い押し（5s 後に 1 回）で倒れない最大 [rad/s]（6 通り: fn10.5 b0.7/1.0/1.2, fn13.5 b0.7/1.0/1.2）')
    for nm, K in CANDS:
        mx = []
        for fn, b in PLANTS:
            best = 0.0
            for p in (0.6, 1.0, 1.5, 2.0):
                log, fell = run(K, fn, b, tend=7.0, dc_g=1.0, push=p)
                if fell: break
                best = p
            mx.append(best)
        print(f'{nm:8s} ' + '  '.join(f'{v:.1f}' for v in mx))
    print('\n===== 場面 3: 初期の傾きから（3s、押しなし）: 転倒 / 最大の傾き [deg]（6 通り）')
    for nm, K in CANDS:
        row = []
        for q0 in (3.0, 6.0):
            res = []
            for fn, b in PLANTS:
                log, fell = run(K, fn, b, tend=3.0, dc_g=1.0, push=0.0, q0=q0)
                res.append('倒' if fell else f'{np.abs(log[:, 4]).max() / D2R:.1f}')
            row.append(f'{q0:.0f}°: ' + ' '.join(res))
        print(f'{nm:8s} ' + ' | '.join(row))
