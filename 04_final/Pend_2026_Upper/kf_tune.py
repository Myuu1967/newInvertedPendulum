# Pend_2026_kf Step A: KF のオフライン調整（10ms ログ、ビルド不要）
#   ログの enc・Pdr・Pa・V で KF を 10ms で回し、kf_plot.py と同じ基準（真値の代わり）との誤差を比べる
#   A0 今の設定の再現（ファームの KF の誤差と比べる）/ A1 SIG_ANG / A2 qw / A3 Pa の観測に車体の加速度を入れる
#   A3 の観測の式: Pa ≈ θp − ((Rw + h) θ̈p + Rw θ̈w) / g（θw はエンコーダ = 車体に対する角度、x = Rw(θp + θw)）
#      θ̈ はモデルから A x + B (V + d) で求める（C に加えて入力 V の直達項 D）。h は回帰で当てはめる
# 使い方: python kf_tune.py [CSV ...]（省略時は data/ の 10 秒以上のログ）
import sys
import glob
import os
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy import signal
import pend_kf as pk
import pend_sim as ps
import kf_compare as kc
import kf_plot as kp

D2R = pk.D2R
T = 0.01
IDX = [0, 2, 1, 3]   # 表示の並び P, Pd, W, Wd → 状態 [θp, θw, θ̇p, θ̇w] の列
NAMES = ['P', 'Pd', 'W', 'Wd']


def design(qp, qw, qd, sig_ang, h=None):
    A, B = pk.kf_model()
    Ad, Bd, Qd = pk.c2d(A, B, T, np.diag([0, 0, qp, qw, qd]))
    C = pk.C.copy()
    D = np.zeros(3)
    if h is not None:
        C[2] = np.eye(5)[0] - ((ps.Rw + h) * A[2] + ps.Rw * A[3]) / ps.g
        D[2] = -((ps.Rw + h) * B[2] + ps.Rw * B[3]) / ps.g
    R = np.diag(np.square([pk.SIG_ENC, pk.SIG_GYRO, sig_ang * D2R]))
    P = solve_discrete_are(Ad.T, C.T, Qd, R)
    L = P @ C.T @ np.linalg.inv(C @ P @ C.T + R)
    return dict(Ad=Ad, Bd=Bd, C=C, D=D, L=L)


def run(lg, kf):
    b, a = pk.notch(1 / T)
    pdr = lg['Pdr'] * D2R
    g = signal.lfilter(b, a, pdr, zi=signal.lfilter_zi(b, a) * pdr[0])[0]
    Y = np.c_[lg['enc'] * D2R, g, lg['Pa'] * D2R]
    xh = np.r_[Y[0, 2], Y[0, 0], g[0], 0, 0]
    X = np.zeros((len(Y), 5))
    vp = 0.0
    for k in range(len(Y)):
        xf = xh + kf['L'] @ (Y[k] - kf['C'] @ xh - kf['D'] * vp)
        X[k] = xf
        xh = kf['Ad'] @ xf + kf['Bd'] * lg['V'][k]
        vp = lg['V'][k]
    return np.c_[X[:, 0], X[:, 1], X[:, 2], X[:, 3]] / D2R, X[:, 4]


def gain_phase(x, ref):
    f, Pxy = signal.csd(ref, x, fs=100, nperseg=512)
    _, Pxx = signal.welch(ref, fs=100, nperseg=512)
    i = np.argmax(Pxx[1:]) + 1
    H = Pxy[i] / Pxx[i]
    return abs(H), np.angle(H, deg=True)


def score(lgs, X4s):
    """X4s: ログ毎の [θp, θw, θ̇p, θ̇w] [deg]。ログ平均の指標"""
    rows = []
    for lg, X4 in zip(lgs, X4s):
        r = lg['ref']; sl = lg['sl']
        e = [np.sqrt(np.mean((X4[sl, j] - r[sl, j])**2)) for j in IDX]
        lag = [pk.lag_ms(X4[sl, j], r[sl, j]) for j in IDX]
        gp = gain_phase(X4[sl, 0], r[sl, 0])
        ev = pk.volts(X4)[sl] - pk.volts(r)[sl]
        v = pk.volts(X4)[sl]
        rows.append(e + lag + [gp[0], gp[1], np.sqrt(np.mean(ev**2)), pk.hf_rms(ev), pk.hf_rms(v), np.mean(np.abs(np.diff(v)))])
    return np.mean(rows, axis=0)


HEAD = (f'{"":22s}| 誤差 RMS  P     Pd     W     Wd   | 遅れ[ms] P   Pd   W   Wd  | P 振幅 位相 | '
        f'V 誤差 全体 5Hz以上 | V 5Hz以上 |ΔV|')


def line(name, s):
    return (f'{name:22s}| {s[0]:6.3f} {s[1]:5.2f} {s[2]:5.3f} {s[3]:5.1f} | {s[4]:5.1f} {s[5]:4.1f} {s[6]:4.1f} {s[7]:4.1f} | '
            f'{s[8]:4.2f} {s[9]:+4.0f}° | {s[10]:6.3f} {s[11]:6.3f}     | {s[12]:6.3f} {s[13]:6.3f}')


def fit_h(lgs):
    """Pa = c0 + c1 θp + c2 θ̈p + c3 θ̈w（基準から、rad）。モデルは c1=1, c2=−(Rw+h)/g, c3=−Rw/g"""
    Xs, ys = [], []
    for lg in lgs:
        r = lg['ref'] * D2R; sl = lg['sl']; t = lg['t']
        bl, al = signal.butter(2, 5, fs=100)
        pdd = np.gradient(r[:, 2], t); wdd = np.gradient(r[:, 3], t)
        pa = signal.filtfilt(bl, al, lg['Pa'] * D2R)
        Xs.append(np.c_[np.ones(len(t)), r[:, 0], pdd, wdd][sl]); ys.append(pa[sl])
    X = np.vstack(Xs); y = np.concatenate(ys)
    c, *_ = np.linalg.lstsq(X, y, rcond=None)
    res = y - X @ c
    print(f'  回帰 Pa = {c[0] / D2R:+.2f}° + {c[1]:.3f}·θp {c[2]:+.5f}·θ̈p {c[3]:+.5f}·θ̈w  （残差 σ {res.std() / D2R:.2f}°、Pa の σ {y.std() / D2R:.2f}°）')
    print(f'  モデルの値: θp 1, θ̈w −Rw/g = {-ps.Rw / ps.g:+.5f} → θ̈p の係数から h = {-c[2] * ps.g - ps.Rw:.3f} m')
    # θp の係数を 1 に固定して h だけ当てはめ
    X2 = np.c_[X[:, 0], X[:, 2]]
    y2 = y - X[:, 1] + ps.Rw / ps.g * X[:, 3]
    c2, *_ = np.linalg.lstsq(X2, y2, rcond=None)
    h = -c2[1] * ps.g - ps.Rw
    res2 = y2 - X2 @ c2
    print(f'  θp=1・θ̈w=−Rw/g に固定して h だけ当てはめ: h = {h:.3f} m（残差 σ {res2.std() / D2R:.2f}°）')
    return h, res2.std() / D2R


def main(paths):
    lgs = []
    for p in paths:
        lg = kc.load(p)
        if len(lg['t']) < 1000:
            continue
        lg['ref'] = kp.refs(lg)
        lg['sl'] = slice(100, len(lg['t']) - 100)
        lgs.append(lg)
        print('ログ', os.path.basename(p))
    qp, qw, qd = pk.Q_SEL
    sa0 = pk.SIG_ANG / D2R

    print('\n=== A0 再現: ファームの KF（1ms）と、同じ設定のオフライン KF（10ms）')
    print(HEAD)
    print(line('今の処理（MA70）', score(lgs, [lg['now'] for lg in lgs])))
    print(line('ファームの KF', score(lgs, [lg['kf'] for lg in lgs])))
    print(line(f'オフライン KF 今の設定', score(lgs, [run(lg, design(qp, qw, qd, sa0))[0] for lg in lgs])))

    print(f'\n=== A1 SIG_ANG（Pa の雑音 [deg]、今 {sa0:.0f}）  qp={qp} qw={qw} qd={qd}')
    print(HEAD)
    for sa in [0.5, 1, 2, 3, 5, 10, 30]:
        print(line(f'SIG_ANG {sa:g}', score(lgs, [run(lg, design(qp, qw, qd, sa))[0] for lg in lgs])))

    print(f'\n=== A2 qw（車輪の加速度の雑音、今 {qw:g}）  SIG_ANG={sa0:g}')
    print(HEAD)
    for q in [0.3, 1, 3, 10, 30]:
        print(line(f'qw {q:g}', score(lgs, [run(lg, design(qp, q, qd, sa0))[0] for lg in lgs])))

    print('\n=== A3 Pa の観測に車体の加速度を入れる')
    h, sres = fit_h(lgs)
    print(HEAD)
    for sa in [0.5, 1, 2, 3]:
        print(line(f'加速度入り SIG_ANG {sa:g}', score(lgs, [run(lg, design(qp, qw, qd, sa, h))[0] for lg in lgs])))
    for q in [1, 3]:
        print(line(f'加速度入り 1° qw {q:g}', score(lgs, [run(lg, design(qp, q, qd, 1.0, h))[0] for lg in lgs])))


if __name__ == '__main__':
    main(sys.argv[1:] or sorted(glob.glob(os.path.join(kc.DATA, 'pend_*.csv'))))
