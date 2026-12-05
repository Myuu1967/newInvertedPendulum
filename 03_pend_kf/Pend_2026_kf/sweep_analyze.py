# 正弦波の掃引（pend.py の s キー）のログから、周波数ごとに V→Pd・V→enc の応答を求め、剛体の線形モデルと比べる
#   閉ループなので、足した正弦波 d を基準に Pd/d と V/d を取り、その比で V→Pd を出す（制御が雑音に反応した分の偏りを避ける）
#   Pd はジャイロの生の値 Pdr（ログ 11 列目）を使う（MA7 は 10ms 周期で 14.3Hz にゲイン0があり 12〜15Hz が測れない）。Pdr のない古いログは Pd と移動平均の補正
#   V の保持（ZOH）の遅れを差し引いた「残り」がモデルにない遅れ。enc は振幅が 1 カウント（0.9°）より小さい高い周波数では当てにならない
# 使い方: python sweep_analyze.py pend_20261018_xxxxxx [...]   （data/ のファイル名、拡張子なし）
import os, sys
import numpy as np
from osc_analyze import plant, lockin

D = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data') + '/'
SKIP = 1.0   # 周波数の切り替わり直後は捨てる [s]


def header_val(hdr, key, default):
    for w in hdr.split():
        if w.startswith(key + '='):
            try:
                return float(w.split('=')[1])
            except ValueError:
                pass
    return default


def analyze(name):
    path = D + name + '.csv'
    hdr = open(path, encoding='utf-8').readline()
    d = np.genfromtxt(path, delimiter=',', skip_header=1, names=True)
    pd_ms, pd_pts = header_val(hdr, 'pd_ma', 70), header_val(hdr, 'pd_pts', 7)
    T = pd_ms / pd_pts / 1000   # 制御周期 [s]
    raw = 'Pdr' in d.dtype.names
    print(f'\n{name}  {hdr.strip()}  周期 {T * 1000:.0f}ms  Pd: {"生の値 Pdr" if raw else "移動平均後（補正）"}')
    print(' f[Hz]  秒  d[V]  V/d        | Pd/V [deg/s/V]  位相 | 残り: 位相  ゲイン | enc/V [deg/V] 位相 | 残り: 位相  ゲイン | 残り位相→むだ時間 Pd/enc [ms]')
    out = []
    # fi が同じ値で続く区間ごと（振幅を変えて掃引を繰り返すと同じ周波数が複数回ある）
    edges = np.flatnonzero(np.diff(d['fi']) != 0) + 1
    for seg in np.split(np.arange(len(d)), edges):
        f = d['fi'][seg[0]]
        if f <= 0:
            continue
        if out and f < out[-1][0]:
            print()   # 次の掃引
        sd = d[seg]
        sd = sd[sd['run'] == 1]
        t = sd['t_ms'] / 1000
        if len(t) < 2:
            continue
        k = t >= t[0] + SKIP
        t, s = t[k], sd[k]
        if len(t) < 50:
            print(f'{f:5.1f}  データ不足（{len(t) * T:.1f}s）')
            continue
        zd = lockin(t, s['d'], f)
        zV, zPd, zE = [lockin(t, s[c], f) / zd for c in ('V', 'Pdr' if raw else 'Pd', 'enc')]
        gPd, gE = zPd / zV, zE / zV
        om = 2 * np.pi * f
        H = 1.0 if raw else np.mean(np.exp(-1j * om * T * np.arange(int(pd_pts))))   # Pd の移動平均
        zoh = np.exp(-1j * om * T / 2)                                 # V は次の周期まで保持
        qp, qw = plant(f)
        rP = gPd / ((1j * om * qp * 180 / np.pi) * H * zoh)
        rE = gE / (qw * 180 / np.pi * zoh)
        aP, aE = np.degrees(np.angle(rP)), np.degrees(np.angle(rE))
        print(f'{f:5.1f} {t[-1] - t[0]:4.1f} {abs(zd):5.2f} {abs(zV):4.2f}∠{np.degrees(np.angle(zV)):+4.0f}° '
              f'| {abs(gPd):6.2f} {np.degrees(np.angle(gPd)):+5.0f}° | {aP:+6.0f}° {abs(rP):5.2f} '
              f'| {abs(gE):6.2f} {np.degrees(np.angle(gE)):+5.0f}° | {aE:+6.0f}° {abs(rE):5.2f} '
              f'| {-aP / 360 / f * 1000:5.1f} / {-aE / 360 / f * 1000:5.1f}')
        out.append((f, rP, rE))
    return out


if __name__ == '__main__':
    for n in sys.argv[1:]:
        analyze(n)
