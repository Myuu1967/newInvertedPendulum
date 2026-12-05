# 7Hz の振動の調査 Step 4: 対策の候補を線形モデル（KF で制御、1ms）で比べる（ビルド不要）
#   実機のばらつき（12 通り）: 共振 fn 10.5 / 13.5Hz × b 0.7 / 1.0 / 1.2 × 遅れ 0 / 3ms
#     fn 10.5 は Step 2 の振動区間の実測（7.5Hz で b×1 比 0.85・−13°）に b0.7 で合う値、13.5 は 10/18 の掃引の当てはめ
#   指標: 4〜12Hz の極の増加率の最悪（正 = 不安定）と安定な通りの数、ゆっくりした極（<3Hz）の最も遅い減衰、
#         ジャイロ → V のゲイン（20〜50Hz の平均。V の細かい揺れ・車輪を張り付かせない要因の目安。今を 1 とした比）
#   候補: kg / damp（V に −damp·θ̂̇w を足す = 粘性の制動）/ LQR の R・Q を変えて設計し直す / KF の qp
# 使い方: python compare_fix.py
import numpy as np
from scipy.linalg import solve_discrete_are
import stab_kf as sk
import pend_kf as pk

T = sk.T
UNC = [(fn, b, dl) for fn in (10.5, 13.5) for b in (0.7, 1.0, 1.2) for dl in (0, 3)]


def lqr_K(R=50.0, q=(100.0, 1.0, 10.0, 1.0)):
    """linearAnalysis.py と同じモデル（文献のモーター定数）を 1ms で離散化して LQR。q は [θp, θw, θ̇p, θ̇w] の重み。戻りは [θp, θ̇p, θw, θ̇w]"""
    Mw, Mp, Rw, Rp, Ip, Iw, g = 0.026, 0.2122, 0.028, 0.0561, 0.000472, 1.0192e-5, 9.8
    n, Im, kt, kb, Rm = 64.8, 2.813e-7, 0.0018, 0.0024, 2.4
    al = (Mw + Mp) * Rw**2 + Mp * Rp**2 + Ip + Iw; be = Mp * Rw * Rp; ga = (Mw + Mp) * Rw**2 + Iw
    Mi = np.linalg.inv(np.array([[al + 2 * be, ga + be], [ga + be, ga + n**2 * Im]]))
    Dc, Bc = n**2 * kt * kb / Rm, n * kt / Rm
    A = np.zeros((4, 4)); A[0, 2] = A[1, 3] = 1
    A[2:, 0] = Mi[:, 0] * Mp * g * Rp; A[2:, 3] = -Mi[:, 1] * Dc
    B = np.zeros(4); B[2:] = Mi[:, 1] * Bc
    Ad, Bd = pk.c2d(A, B, T); Bm = Bd[:, None]
    P = solve_discrete_are(Ad, Bm, np.diag(q), np.array([[R]]))
    K = -(Bm.T @ P @ Ad).ravel() / (R + (Bm.T @ P @ Bm).item())
    return K[[0, 2, 1, 3]]   # ファームの K（V = K·x）の符号


def evaluate(K, kg=1.0, damp=0.0, kf=None):
    Ke = K.copy(); Ke[3] -= damp / kg
    sk.K = Ke
    worst, nst, slow = -1e9, 0, 1e9
    for fn, b, dl in UNC:
        sk.RESO = dict(fn=fn, zeta=0.25)
        F, G, H = sk.build('kf', b, kg, delay=dl, kf=kf)
        s, f = sk.poles(F, G, H)
        m = (f >= 4) & (f <= 12)
        worst = max(worst, s.real[m].max())
        nst += np.max(np.abs(np.linalg.eigvals(F + np.outer(G, H)))) < 1
        if (fn, b, dl) == (13.5, 0.7, 0):
            ms = (f < 3) & (np.abs(s) > 0.5)
            slow = -s.real[ms].max()
    sk.RESO = dict(fn=13.5, zeta=0.25)
    hg = gyro_gain(Ke, kg, kf)
    sk.K = pk.K_LQR
    return worst, nst, slow, hg


def gyro_gain(K, kg, kf, fr=np.linspace(20, 50, 31)):
    """KF の制御器: ジャイロ（ノッチ前）→ V の周波数応答の大きさの平均（実機と切り離して制御器だけ）"""
    from scipy import signal
    bn, an = pk.notch(1 / T)
    Az, Bz, Cz, Dz = signal.tf2ss(bn, an)
    nz = len(Az)
    def step(s, u):
        z, xh = s[:nz], s[nz:]
        g = (Cz @ z).item() + Dz.item() * u
        xf = xh + kf['L'] @ (np.array([0.0, g, 0.0]) - pk.C @ xh)
        V = kg * (K[0] * xf[0] + K[1] * xf[2] + K[2] * xf[1] + K[3] * xf[3])
        return np.concatenate([Az @ z + Bz[:, 0] * u, kf['Ad'] @ xf + kf['Bd'] * V]), V
    dim = nz + 5
    F = np.column_stack([step(e, 0)[0] for e in np.eye(dim)]); G = step(np.zeros(dim), 1)[0]
    H = np.array([step(e, 0)[1] for e in np.eye(dim)]); J = step(np.zeros(dim), 1)[1]
    I = np.eye(dim)
    return np.mean([abs(H @ np.linalg.solve(np.exp(2j * np.pi * f * T) * I - F, G) + J) for f in fr])


if __name__ == '__main__':
    kf0 = pk.design(T, *pk.Q_SEL)
    K50 = lqr_K(50)
    print('LQR の再現: R=50 →', np.round(K50, 4), ' ファーム', pk.K_LQR)
    base = evaluate(pk.K_LQR, kf=kf0)
    cands = [('今（K R=50, kg1.0）', pk.K_LQR, 1.0, 0.0, kf0),
             ('kg 0.9', pk.K_LQR, 0.9, 0.0, kf0),
             ('kg 0.8', pk.K_LQR, 0.8, 0.0, kf0)]
    cands += [(f'damp {c}（粘性の制動）', pk.K_LQR, 1.0, c, kf0) for c in (0.05, 0.1, -0.025, -0.05, -0.1)]
    cands += [(f'damp {c}・kg0.9', pk.K_LQR, 0.9, c, kf0) for c in (0.05, 0.1)]
    cands += [(f'LQR R={R}', lqr_K(R), 1.0, 0.0, kf0) for R in (100, 200, 400)]
    cands += [(f'LQR R=50 θ̇w の重み {w}', lqr_K(50, (100, 1, 10, w)), 1.0, 0.0, kf0) for w in (10, 30)]
    cands += [(f'KF qp={qp}', pk.K_LQR, 1.0, 0.0, pk.design(T, qp, *pk.Q_SEL[1:])) for qp in (0.03, 0.01)]
    print(f'\n{"候補":28s} | 4〜12Hz の極 最悪[1/s] 安定/12 | ゆっくりした極の減衰[1/s] | ジャイロ→V（今=1） | K [θp, θ̇p, θw, θ̇w]')
    for name, K, kg, damp, kf in cands:
        w, nst, slow, hg = evaluate(K, kg, damp, kf)
        Ke = K.copy(); Ke[3] -= damp / kg
        print(f'{name:28s} | {w:+7.2f} {nst:3d} | {slow:6.2f} | {hg / base[3]:.2f} | {np.round(kg * Ke, 3)}')
