# Pend_2026_kf 全体の定常カルマンフィルタ（Step 1: 設計・既存ログでのオフライン比較・共振入りモデルでの閉ループ安定。ビルド不要）
#   状態 x = [θp, θw, θ̇p, θ̇w, d]（rad, rad/s。d = 入力外乱 [V]、ランダムウォーク）、入力 V（ẋ = A x + B (V + d)）
#   観測 y = [エンコーダ θw, ジャイロ θ̇p（13.5Hz ノッチ後）, 角度 θp]
#   モデルは pend_sim.py の剛体（低速同定モーター、b×0.7 = 掃引の当てはめ）。閉ループは共振入り（13.5Hz, ζ0.25）で評価
#   オフライン（10ms ログ）: 角度の観測は加速度の角度がログにないので、P（相補フィルタ＋MA70）を 34.5ms 進めて代用
# 使い方: python pend_kf.py [CSV ...]（省略時は 10/21 の 11 本＋10/22 080514）
#         python pend_kf.py --export   … Q_SEL の 1ms のゲインを kf_gain.h に書き出す（Pend_2026_kf のファーム用）
import sys
import glob
import os
import numpy as np
from scipy.linalg import expm, solve_discrete_are
from scipy import signal
import pend_sim as ps

D2R = np.pi / 180
SIG_ENC = 0.9 * D2R / np.sqrt(12)   # エンコーダの量子化
SIG_GYRO = 2.0 * D2R                # ログの Pdr の 2 次差分から 1.6〜2.4deg/s
SIG_ANG = 2.0 * D2R                 # 加速度の角度（振動・水平加速度を含む想定）。2026-10-23 Step A で 1 → 2（倒立中の加速で Pa が歪むので信用しすぎない）
NOTCH_F, NOTCH_Q = 13.5, 1.5
K_LQR = np.array([26.386, 3.398, 0.1401, 0.4182])   # motor.c の −K（R=50）: [θp, θ̇p, θw, θ̇w]
MODEL_KF = dict(b_scale=0.7)
MODEL_RESO = dict(b_scale=0.7, fn=13.5, zeta=0.25)
Q_SEL = (0.1, 1.0, 0.1)    # qp, qw, qd。2026-10-22 Step 1 は尤度で (0.1, 10, 0.1)、2026-10-23 Step A で qw 10 → 1（V の細かい揺れ −25%、候補1）
C = np.zeros((3, 5)); C[0, 1] = C[1, 2] = C[2, 0] = 1
DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'Pend_2026', 'data')   # Step 1 の既存ログ（Pend_2026）
RUNS = ['20261021_221542', '20261021_221720', '20261021_221928', '20261021_223206', '20261021_223508', '20261021_224107',
        '20261021_224825', '20261021_225134', '20261021_225715', '20261021_225920', '20261021_230140', '20261022_080514']


def kf_model():
    A, B = ps.plant_c(**MODEL_KF)
    Aa = np.zeros((5, 5)); Aa[:4, :4] = A; Aa[:4, 4] = B
    return Aa, np.r_[B, 0]


def c2d(A, B, T, Qc=None):
    n = len(B)
    E = expm(np.block([[A, B[:, None]], [np.zeros((1, n + 1))]]) * T)
    Ad, Bd = E[:n, :n], E[:n, n]
    if Qc is None:
        return Ad, Bd
    F = expm(np.block([[-A, Qc], [np.zeros((n, n)), A.T]]) * T)   # Van Loan
    return Ad, Bd, F[n:, n:].T @ F[:n, n:]


def design(T, qp, qw, qd, sig=(SIG_ENC, SIG_GYRO, SIG_ANG)):
    """定常 KF。qp・qw: θ̈p・θ̈w のプロセスノイズ [rad²/s³]、qd: d のランダムウォーク [V²/s]。L は観測更新（x̂k|k）のゲイン"""
    A, B = kf_model()
    Ad, Bd, Qd = c2d(A, B, T, np.diag([0, 0, qp, qw, qd]))
    R = np.diag(np.square(sig))
    P = solve_discrete_are(Ad.T, C.T, Qd, R)
    S = C @ P @ C.T + R
    L = P @ C.T @ np.linalg.inv(S)
    return dict(Ad=Ad, Bd=Bd, L=L, S=S, P=P, T=T)


def notch(fs):
    b, a = signal.iirnotch(NOTCH_F, NOTCH_Q, fs)
    return b, a


# ---------------- オフライン（10ms ログ） ----------------
def load(run):
    a = np.genfromtxt(os.path.join(DATA, f'pend_{run}.csv'), delimiter=',', skip_header=2)
    a = a[a[:, 7] == 1]
    t = a[:, 0] / 1000
    return dict(t=t, P=a[:, 1], Pd=a[:, 2], W=a[:, 3], Wd=a[:, 4], enc=a[:, 5], V=a[:, 6], Pdr=a[:, 10])


def run_kf(lg, kf):
    t = lg['t']; T = kf['T']
    b, a = notch(1 / T)
    g = signal.lfilter(b, a, lg['Pdr'] * D2R, zi=signal.lfilter_zi(b, a) * lg['Pdr'][0] * D2R)[0]
    ang = np.interp(t + 0.0345, t, lg['P']) * D2R   # MA70 の遅れを戻して加速度の角度の代わりに
    Y = np.c_[lg['enc'] * D2R, g, ang]
    xh = np.r_[ang[0], Y[0, 0], g[0], 0, 0]
    X = np.zeros((len(t), 5)); nu = np.zeros((len(t), 3))
    for k in range(len(t)):
        nu[k] = Y[k] - C @ xh
        xf = xh + kf['L'] @ nu[k]
        X[k] = xf
        xh = kf['Ad'] @ xf + kf['Bd'] * lg['V'][k]
    return X, nu


def nll(runs_data, kf):
    """enc・ジャイロのイノベーションの負の対数尤度（角度はオフラインでは MA70 を通した代用なので除く）"""
    S2 = kf['S'][:2, :2]
    Si = np.linalg.inv(S2); ld = np.log(np.linalg.det(S2))
    s = 0.0; n = 0; nis = np.zeros(3)
    for lg in runs_data:
        _, nu = run_kf(lg, kf)
        nu = nu[50:]
        nis += (nu**2).sum(0)
        nu = nu[:, :2]
        s += np.einsum('ij,jk,ik->', nu, Si, nu) + ld * len(nu); n += len(nu)
    return s / n, nis / n / np.diag(kf['S'])


def refs(lg):
    """遅れのない基準（前後対称のフィルタ）: θp, θw, θ̇p, θ̇w [deg, deg/s]"""
    fs = 100
    bn, an = notch(fs)
    bl, al = signal.butter(2, 8, fs=fs)
    pd = signal.filtfilt(bl, al, signal.filtfilt(bn, an, lg['Pdr']))
    wd = signal.filtfilt(bl, al, np.gradient(lg['enc'], lg['t']))
    return np.c_[np.interp(lg['t'] + 0.0345, lg['t'], lg['P']), lg['enc'], pd, wd]


def lag_ms(x, r, T=0.01, maxlag=15):
    x = x - x.mean(); r = r - r.mean()
    c = np.array([np.dot(x[maxlag + k:len(x) - maxlag + k], r[maxlag:len(r) - maxlag]) for k in range(-maxlag, maxlag + 1)])
    i = int(np.argmax(c))
    if 0 < i < len(c) - 1:
        i = i + 0.5 * (c[i - 1] - c[i + 1]) / (c[i - 1] - 2 * c[i] + c[i + 1])
    return (i - maxlag) * T * 1000


def hf_rms(x, fs=100, fc=5):
    b, a = signal.butter(2, fc, 'high', fs=fs)
    return np.sqrt(np.mean(signal.filtfilt(b, a, x)**2))


def volts(x4):   # x4 = [θp, θw, θ̇p, θ̇w]（deg 系）→ LQR の V（kg=1）
    return D2R * (K_LQR[0] * x4[:, 0] + K_LQR[1] * x4[:, 2] + K_LQR[2] * x4[:, 1] + K_LQR[3] * x4[:, 3])


# ---------------- 閉ループ（1ms、共振入り） ----------------
def closed_loop_kf(kf, kg, model=MODEL_RESO, dcomp=False):
    A, B = ps.plant_c(**model)
    Ad, Bd = c2d(A, B, kf['T'])
    nx = len(Bd)
    b, a = notch(1 / kf['T'])
    Az, Bz, Cz, Dz = signal.tf2ss(b, a)
    nz = len(Az)
    dim = nx + nz + 5

    def step(s):
        x, z, xh = s[:nx], s[nx:nx + nz], s[nx + nz:]
        g = (Cz @ z).item() + Dz.item() * x[2]
        nu = np.array([x[1], g, x[0]]) - C @ xh
        xf = xh + kf['L'] @ nu
        V = kg * (K_LQR[0] * xf[0] + K_LQR[1] * xf[2] + K_LQR[2] * xf[1] + K_LQR[3] * xf[3])
        if dcomp:
            V -= xf[4]
        return np.concatenate([Ad @ x + Bd * V, Az @ z + Bz[:, 0] * x[2], kf['Ad'] @ xf + kf['Bd'] * V])

    lam = np.linalg.eigvals(np.column_stack([step(e) for e in np.eye(dim)]))
    sig = np.log(np.abs(lam)) / kf['T']
    f = np.abs(np.angle(lam)) / (2 * np.pi * kf['T'])
    osc = f > 1.0
    i = np.flatnonzero(osc)[np.argmax(sig[osc])]
    return sig[i], f[i], sig.max()


def kg_range(stable, lo=0.1, hi=3.0, n=59):
    ks = np.linspace(lo, hi, n)
    ok = [k for k in ks if stable(k)]
    return f'{min(ok):.2f}〜{max(ok):.2f}' if ok else 'なし'


def export_header(path, T=0.001):
    kf = design(T, *Q_SEL)
    b, a = notch(1 / T)
    fl = lambda v: f'{v:.9e}f'
    mat = lambda M: ',\n'.join('    { ' + ', '.join(fl(v) for v in row) + ' }' for row in M)
    txt = f'''// 自動生成: python pend_kf.py --export（手で編集しない）
// 全体の定常 KF: 状態 [θp(balance 基準), θw, θ̇p, θ̇w] [rad, rad/s], d [V]、観測 [enc θw, ジャイロ θ̇p（ノッチ後）, 加速度の角度 θp]
// モデル: pend_sim.py の剛体 b×{MODEL_KF['b_scale']}、qp={Q_SEL[0]} qw={Q_SEL[1]} qd={Q_SEL[2]}、σ enc {SIG_ENC / D2R:.3f}° gyro {SIG_GYRO / D2R:.1f}deg/s angle {SIG_ANG / D2R:.1f}°
// ノッチ {NOTCH_F}Hz Q{NOTCH_Q}（ジャイロ）、周期 {T * 1e6:.0f}us
#pragma once
#if CTRL_PERIOD_US != {T * 1e6:.0f}
#error "kf_gain.h は CTRL_PERIOD_US={T * 1e6:.0f} 用。python pend_kf.py --export で作り直す"
#endif
static const float KF_AD[5][5] = {{
{mat(kf['Ad'])}
}};
static const float KF_BD[5] = {{ {', '.join(fl(v) for v in kf['Bd'])} }};
static const float KF_L[5][3] = {{
{mat(kf['L'])}
}};
static const float KF_NB[3] = {{ {', '.join(fl(v) for v in b / a[0])} }};
static const float KF_NA[3] = {{ {', '.join(fl(v) for v in a / a[0])} }};
'''
    with open(path, 'w', encoding='utf-8', newline=chr(13) + chr(10)) as f:
        f.write(txt)
    print(f'書き出し: {path}')


if __name__ == '__main__':
    if '--export' in sys.argv:
        export_header(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'kf_gain.h'))
        sys.exit()
    files = sys.argv[1:]
    runs = [os.path.basename(f)[5:20] for f in files] if files else RUNS
    data = [load(r) for r in runs]
    ps.K = K_LQR.copy()

    # 1) Q の選択（10ms ログでの尤度）
    print('=== 1) Q の走査（10ms ログ、enc・ジャイロの負の対数尤度、小さいほどよい）')
    best = None
    QP = [1e-4, 1e-3, 1e-2, 1e-1, 1]
    QW = [1e-2, 1e-1, 1, 10, 100]
    for qd in [1e-3, 1e-2, 1e-1]:
        print(f'  qd={qd:.0e}（行 qp = {QP}、列 qw = {QW}）')
        for qp in QP:
            row = []
            for qw in QW:
                v, nis = nll(data, design(0.01, qp, qw, qd))
                row.append(v)
                if best is None or v < best[0]:
                    best = (v, qp, qw, qd, nis)
            print(f'    qp={qp:6.0e} | ' + ' '.join(f'{v:7.3f}' for v in row))
    _, qp, qw, qd, nis = best
    if (qp, qw, qd) != Q_SEL:
        print(f'  ※ Q_SEL {Q_SEL} と違う（--export は Q_SEL を使う）')
    print(f'  → qp={qp:.0e}, qw={qw:.0e}, qd={qd:.0e}  NIS（1 が理想）enc {nis[0]:.2f} / gyro {nis[1]:.2f} / angle {nis[2]:.2f}（angle は代用）')

    # 2) オフライン比較
    kf10 = design(0.01, qp, qw, qd)
    print('\n=== 2) 今の処理（MA70）と KF の比較（10ms ログ、基準 = 前後対称のフィルタ）')
    names = ['P [deg]', 'W [deg]', 'Pd [deg/s]', 'Wd [deg/s]']
    acc = {k: [] for k in ['lag_c', 'lag_k', 'err_c', 'err_k', 'hf_c', 'hf_k']}
    vrow = []
    dh = []
    for r, lg in zip(runs, data):
        X, _ = run_kf(lg, kf10)
        Xk = np.c_[X[:, 0], X[:, 1], X[:, 2], X[:, 3]] / D2R
        Xc = np.c_[lg['P'], lg['W'], lg['Pd'], lg['Wd']]
        Rf = refs(lg)
        sl = slice(100, len(lg['t']) - 100)
        acc['lag_c'].append([lag_ms(Xc[sl, j], Rf[sl, j]) for j in range(4)])
        acc['lag_k'].append([lag_ms(Xk[sl, j], Rf[sl, j]) for j in range(4)])
        acc['err_c'].append([np.sqrt(np.mean((Xc[sl, j] - Rf[sl, j])**2)) for j in range(4)])
        acc['err_k'].append([np.sqrt(np.mean((Xk[sl, j] - Rf[sl, j])**2)) for j in range(4)])
        acc['hf_c'].append([hf_rms(Xc[sl, j]) for j in range(4)])
        acc['hf_k'].append([hf_rms(Xk[sl, j]) for j in range(4)])
        vc = volts(Xc[sl]); vk = volts(Xk[sl])
        vrow.append([hf_rms(vc), hf_rms(vk), np.mean(np.abs(np.diff(vc))), np.mean(np.abs(np.diff(vk)))])
        dh.append([X[sl, 4].mean(), X[sl, 4].std()])
    m = {k: np.mean(v, axis=0) for k, v in acc.items()}
    print(f'  {"":12s} | 遅れ[ms] 今 / KF | 誤差 RMS 今 / KF | 5Hz 以上の RMS 今 / KF')
    for j, nm in enumerate(names):
        print(f'  {nm:12s} | {m["lag_c"][j]:6.1f} / {m["lag_k"][j]:6.1f} | {m["err_c"][j]:7.3f} / {m["err_k"][j]:7.3f} | {m["hf_c"][j]:7.3f} / {m["hf_k"][j]:7.3f}')
    vr = np.mean(vrow, axis=0)
    print(f'  LQR の V（kg=1）: 5Hz 以上の RMS 今 {vr[0]:.3f} / KF {vr[1]:.3f} V、10ms 毎の |ΔV| 今 {vr[2]:.3f} / KF {vr[3]:.3f} V')
    for r, (mu, sd) in zip(runs, dh):
        print(f'    d̂ {r}: 平均 {mu:+.3f} V  σ {sd:.3f}')

    # 3) 1ms の KF と閉ループ（共振入り）
    kf1 = design(0.001, qp, qw, qd)
    print('\n=== 3) 1ms の KF ゲイン L（行 = θp, θw, θ̇p, θ̇w, d ／ 列 = enc, gyro, angle）')
    print(np.array2string(kf1['L'], precision=5, suppress_small=True))
    print('  KF の極（予測の Ad(I−LC)、連続換算 [1/s]）:',
          np.array2string(np.sort_complex(np.log(np.linalg.eigvals(kf1['Ad'] @ (np.eye(5) - kf1['L'] @ C)).astype(complex)) / 0.001), precision=1))
    print('\n=== 3) 閉ループ（1ms、プラント = 共振入り b×0.7・13.5Hz・ζ0.25、kg=1）')
    print(f'  {"":24s} | 振動する極: 増加率[1/s] 周波数 | 全体 | 安定な kg')
    for bsc in (0.5, 0.7, 1.0):
        mdl = dict(MODEL_RESO, b_scale=bsc)
        r_, f_, mx = ps.closed_loop(0.001, 1.0, 70, mdl)
        kr = kg_range(lambda k: ps.closed_loop(0.001, k, 70, mdl)[2] < 0)
        nm = f'今（MA70）プラント b×{bsc}'
        print(f'  {nm:24s} | {r_:+7.2f} {f_:6.2f}Hz | {"不安定" if mx >= 0 else "安定  "} | {kr}')
    for dc in (False, True):
        for bsc in (0.5, 0.7, 1.0):
            mdl = dict(MODEL_RESO, b_scale=bsc)
            r_, f_, mx = closed_loop_kf(kf1, 1.0, mdl, dc)
            kr = kg_range(lambda k: closed_loop_kf(kf1, k, mdl, dc)[2] < 0)
            nm = f'KF{"＋d̂ 補償" if dc else ""} プラント b×{bsc}'
            print(f'  {nm:24s} | {r_:+7.2f} {f_:6.2f}Hz | {"不安定" if mx >= 0 else "安定  "} | {kr}')
