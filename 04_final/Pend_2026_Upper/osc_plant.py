# 7Hz の振動の調査 Step 2: 自励振動している区間で、その周波数の実機の伝達（V → enc, V → ジャイロ）を測り、モデル（b×1.0）と比べて実効の b を出す
#   振動の周波数では外乱より振動が大きいので、比 Y(f0)/V(f0) がそのまま実機の伝達になる（閉ループの中でも）
#   区間の車輪の速さ（|Wd| の平均・止まっている割合）も出す
# 使い方: python osc_plant.py
import os
import numpy as np
import pend_sim as ps

D2R = np.pi / 180
HERE = os.path.dirname(os.path.abspath(__file__))
CASES = [   # (ファイル, 開始 s, 終了 s, メモ)  時刻は run 中の最初の行から
    (os.path.join(HERE, 'data', 'pend_20261024_092604.csv'), 41.0, 45.5, 'Pico W ケーブルなし kf=1、押した後'),
    (os.path.join(HERE, '..', 'Pend_2026_kf', 'data', 'pend_20261023_223249.csv'), 7.6, 15.0, 'kf=1、車輪が前へ動き続けた'),
    (os.path.join(HERE, '..', 'Pend_2026', 'data', 'pend_20261018_201528.csv'), None, None, 'kf=0（MA、旧 K R=10・10ms）6.4Hz の自励振動'),
]


def load(path):
    rows = []
    for line in open(path, encoding='utf-8'):
        if line[:1].isdigit():
            try:
                rows.append([float(v) for v in line.split(',')])
            except ValueError:
                pass
    n = min(len(r) for r in rows)
    d = np.array([r[:n] for r in rows])
    d = d[d[:, 7] > 0.5]
    return d


def model_resp(f, b=1.0):
    A, B = ps.plant_c(b_scale=b, fn=13.5, zeta=0.25)
    x = np.linalg.solve(2j * np.pi * f * np.eye(len(B)) - A, B)
    return x[1], x[2]   # θw, θ̇p（V あたり、rad）


def dft(x, f, t):
    w = np.hanning(len(x))
    return np.sum(w * (x - x.mean()) * np.exp(-2j * np.pi * f * t))


if __name__ == '__main__':
    for path, t0, t1, memo in CASES:
        d = load(path)
        t = (d[:, 0] - d[0, 0]) / 1000
        if t0 is None:   # 区間の指定なし: V の 4〜12Hz が最も大きい 4 秒
            best = None
            for a in np.arange(0, t[-1] - 4, 0.5):
                m = (t >= a) & (t < a + 4)
                v = d[m, 6]; s = np.abs(np.fft.rfft((v - v.mean()) * np.hanning(m.sum())))
                fr = np.fft.rfftfreq(m.sum(), 0.01); k = (fr > 4) & (fr < 12)
                if best is None or s[k].max() > best[0]:
                    best = (s[k].max(), a)
            t0, t1 = best[1], best[1] + 4
        m = (t >= t0) & (t < t1)
        tt, V, enc, Pdr, Wd = t[m], d[m, 6], d[m, 5] * D2R, d[m, 10] * D2R, d[m, 4]
        fr = np.linspace(4, 12, 801)
        f0 = fr[np.argmax([abs(dft(V, f, tt)) for f in fr])]
        Vf = dft(V, f0, tt)
        He, Hg = dft(enc, f0, tt) / Vf, dft(Pdr, f0, tt) / Vf
        Me, Mg = model_resp(f0)
        ph = lambda z: np.degrees(np.angle(z))
        print(f'\n{os.path.basename(path)} {t0:.1f}〜{t1:.1f}s  {memo}')
        print(f'  振動 {f0:.2f}Hz  V 振幅 {2 * abs(Vf) / np.hanning(len(V)).sum():.2f}V   車輪 |Wd| 平均 {np.mean(np.abs(Wd)):.0f}deg/s  '
              f'止まっている割合（|Wd|<20）{100 * np.mean(np.abs(Wd) < 20):.0f}%')
        print(f'  V→enc : 実機/モデル(b×1) 振幅 {abs(He) / abs(Me):.2f}  位相差 {ph(He / Me):+.0f}°')
        print(f'  V→ジャイロ: 実機/モデル(b×1) 振幅 {abs(Hg) / abs(Mg):.2f}  位相差 {ph(Hg / Mg):+.0f}°')
