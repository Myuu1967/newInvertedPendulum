# Pend_2026_kf Step 2: ファームの KF（並行計算, ログ 16〜21 列）と今の処理（MA70）の比較
#   基準（遅れなし・前後対称のフィルタ）: θp = Pa の 2Hz 低域, θw = enc, θ̇p = Pdr のノッチ＋8Hz, θ̇w = enc の微分＋8Hz
#   遅れ = 基準との相互相関のピーク [ms]（正 = 基準より遅れ）、誤差 RMS、5Hz 以上の成分、LQR の V に直した |ΔV|
# 使い方: python kf_compare.py [CSV ...]（省略時は data/ の全部）
import sys
import glob
import os
import numpy as np
from scipy import signal
import pend_kf as pk

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data')
NAMES = ['P', 'W', 'Pd', 'Wd']   # volts() の並び [θp, θw, θ̇p, θ̇w]


def load(path):
    a = np.genfromtxt(path, delimiter=',', skip_header=2)
    a = a[a[:, 7] == 1]
    t = a[:, 0] / 1000
    now = np.c_[a[:, 1], a[:, 3], a[:, 2], a[:, 4]]
    kf = np.c_[a[:, 15], a[:, 16], a[:, 17], a[:, 18]]
    return dict(t=t, now=now, kf=kf, enc=a[:, 5], V=a[:, 6], Pdr=a[:, 10], dh=a[:, 19], Pa=a[:, 20])


def refs(lg):
    fs = 100
    bn, an = pk.notch(fs)
    bl, al = signal.butter(2, 8, fs=fs)
    b2, a2 = signal.butter(2, 2, fs=fs)
    p = signal.filtfilt(b2, a2, lg['Pa'])
    pd = signal.filtfilt(bl, al, signal.filtfilt(bn, an, lg['Pdr']))
    wd = signal.filtfilt(bl, al, np.gradient(lg['enc'], lg['t']))
    return np.c_[p, lg['enc'], pd, wd]


def main(paths):
    for path in paths:
        lg = load(path)
        n = len(lg['t'])
        print(f"\n=== {os.path.basename(path)}  運転 {lg['t'][-1] - lg['t'][0]:.1f}s")
        if n < 300:
            print('  短すぎるので省略')
            continue
        sl = slice(50, n - 100)   # 始め 0.5s・終わり 1s（手で止める）を除く
        r = refs(lg)
        print('        遅れ[ms] 今/KF   KF−今   誤差RMS 今/KF     5Hz以上 今/KF')
        for i, nm in enumerate(NAMES):
            x0, x1, rr = lg['now'][sl, i], lg['kf'][sl, i], r[sl, i]
            l0, l1 = pk.lag_ms(x0, rr), pk.lag_ms(x1, rr)
            e0 = np.sqrt(np.mean((x0 - x0.mean() - rr + rr.mean())**2))
            e1 = np.sqrt(np.mean((x1 - x1.mean() - rr + rr.mean())**2))
            print(f'  {nm:3s}  {l0:6.1f} / {l1:6.1f}  {pk.lag_ms(x1, x0):6.1f}   {e0:6.2f} / {e1:6.2f}   '
                  f'{pk.hf_rms(x0):6.2f} / {pk.hf_rms(x1):6.2f}')
        v0, v1 = pk.volts(lg['now']), pk.volts(lg['kf'])
        print(f"  V の再計算と実際の V の差 RMS {np.sqrt(np.mean((v0[sl] - lg['V'][sl])**2)):.3f}V（kg=1, 正弦波なし前提）")
        print(f'  LQR の V: 5Hz以上 今 {pk.hf_rms(v0[sl]):.3f} / KF {pk.hf_rms(v1[sl]):.3f}V、'
              f'|ΔV| 今 {np.mean(np.abs(np.diff(v0[sl]))):.3f} / KF {np.mean(np.abs(np.diff(v1[sl]))):.3f}V')
        print(f"  平均 P {lg['now'][sl, 0].mean():+.2f} / Ph {lg['kf'][sl, 0].mean():+.2f} / Pa {lg['Pa'][sl].mean():+.2f}°、"
              f"Wh−W 平均 {np.mean(lg['kf'][sl, 1] - lg['now'][sl, 1]):+.2f}°")
        print(f"  d̂ 平均 {lg['dh'][sl].mean():+.3f}V σ {lg['dh'][sl].std():.3f}V（範囲 {lg['dh'][sl].min():+.2f}〜{lg['dh'][sl].max():+.2f}）")


if __name__ == '__main__':
    main(sys.argv[1:] or sorted(glob.glob(os.path.join(DATA, 'pend_*.csv'))))
