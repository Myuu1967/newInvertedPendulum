# 積分型サーボ系 S1: 車輪の角度の積分 ∫θw を足した状態フィードバック（KF の推定 θ̂w を積分）を線形モデルで評価（ビルド不要）
#   V = K·[θp, θ̇p, θw, θ̇w] + kI·∫θw（pk.K_LQR と同じ符号の形、kg を含めた値）
#   比べる相手: 今の暫定の設計値（K {24, 3.4, 0.14, 0.42}·kg0.7、積分なし、d̂ の補償 dc_g=1・τ3s）
#   候補: (a) 今の 4 ゲインのまま kI を足す  (b) 5 状態の LQR（Q に ∫θw の重み qI）×0.7
#   外乱は突っつき（インパルス）のみ（ユーザー 2026-10-28）: θ̇p に v0 を与え、傾き・車輪の最大、車輪が ±10° に戻る時間、戻った後の行き過ぎ
#   安定性: c2b と同じ 66 通り（b0.5〜1.5・fn10.5/13.5・遅れ 0/3/5ms）で 4〜12Hz と 4Hz 未満の最小 ζ、最も遅い極の時定数
# 使い方: python s1_servo.py
import numpy as np
from scipy import signal
from scipy.linalg import solve_discrete_are
import pend_sim as ps
import pend_kf as pk

T = 0.001
KF = pk.design(T, *pk.Q_SEL)
K_NOW = 0.7 * np.array([24.0, 3.4, 0.14, 0.42])   # 今の暫定の設計値（motor.c の −K × kg）
FINE = [(fn, b, dl) for fn in (10.5, 13.5) for b in np.round(np.arange(0.5, 1.51, 0.1), 2) for dl in (0, 3, 5)]


def build(Kv, kI, b, fn, delay=0, dgain=0.0, dtau=3.0):
    """開ループ s+ = F s + G u, y = H s（u = 実機への V、y = 制御が出す V）。制御器: ノッチ → KF 更新 → 積分 → V → KF 予測"""
    A, B = ps.plant_c(b_scale=b, fn=fn, zeta=0.25)
    Ad, Bd = pk.c2d(A, B, T)
    nx = len(Bd)
    bn, an = pk.notch(1 / T)
    Az, Bz, Cz, Dz = signal.tf2ss(bn, an)
    nz = len(Az)
    nc = nz + 5 + 2                       # ノッチ, x̂, d̂f, ∫θ̂w
    dim = nx + nc + delay

    def step(s, u):
        x = s[:nx]; c = s[nx:nx + nc]; q = s[nx + nc:]
        z, xh, dl, iw = c[:nz], c[nz:nz + 5], c[nz + 5], c[nz + 6]
        g = (Cz @ z).item() + Dz.item() * x[2]
        xf = xh + KF['L'] @ (np.array([x[1], g, x[0]]) - pk.C @ xh)
        iwn = iw + T * xf[1]
        dln = dl + T / (dtau + T) * (xf[4] - dl)
        V = Kv[0] * xf[0] + Kv[1] * xf[2] + Kv[2] * xf[1] + Kv[3] * xf[3] + kI * iwn - dgain * dln
        y = q[-1] if delay else V
        qn = np.concatenate([[V], q[:-1]]) if delay else q
        cn = np.concatenate([Az @ z + Bz[:, 0] * x[2], KF['Ad'] @ xf + KF['Bd'] * V, [dln, iwn]])
        return np.concatenate([Ad @ x + Bd * u, cn, qn]), y

    F = np.column_stack([step(e, 0)[0] for e in np.eye(dim)])
    G = step(np.zeros(dim), 1)[0]
    H = np.array([step(e, 0)[1] for e in np.eye(dim)])
    return F, G, H


def zetas(Kv, kI, dgain=0.0, unc=FINE):
    z7 = zs = 1.0; nst = 0; slow = 0.0
    for fn, b, dl in unc:
        F, G, H = build(Kv, kI, b, fn, dl, dgain)
        lam = np.linalg.eigvals(F + np.outer(G, H))
        nst += np.max(np.abs(lam)) > 1 + 1e-9   # kI=0 のとき使わない積分の状態はちょうど λ=1（不安定に数えない）
        s = np.log(lam.astype(complex)) / T
        f = np.abs(s.imag) / (2 * np.pi); z = -s.real / np.maximum(np.abs(s), 1e-9)
        m7 = (f >= 4) & (f < 12); ms = (f >= 0.05) & (f < 4)
        if m7.any(): z7 = min(z7, z[m7].min())
        if ms.any(): zs = min(zs, z[ms].min())
        mr = np.abs(s) > 1e-3
        slow = max(slow, (-1 / s.real[mr & (s.real < 0)]).max())   # 最も遅い極の時定数 [s]
    return z7, zs, nst, slow


def push(Kv, kI, dgain=0.0, v0=0.6, tend=8.0, b=1.0):
    """θ̇p に v0 [rad/s]。fn10.5/13.5 の悪い方: 傾きの最大 [deg]、車輪の最大 [deg]、±10° に戻る時間 [s]、戻った後の逆向きの最大 [deg]"""
    out = []
    for fn in (10.5, 13.5):
        F, G, H = build(Kv, kI, b, fn, 0, dgain)
        Fc = F + np.outer(G, H)
        s = np.zeros(len(G)); s[2] = v0
        n = int(tend / T); P = np.zeros(n); W = np.zeros(n)
        for k in range(n):
            P[k], W[k] = s[0], s[1]; s = Fc @ s
        P, W = np.degrees(P), np.degrees(W)
        big = np.flatnonzero(np.abs(W) > 10)
        tr = (big[-1] + 1) * T if len(big) else 0.0
        ipk = np.argmax(np.abs(W)); sgn = np.sign(W[ipk])
        over = max(0.0, (-sgn * W[ipk:]).max())
        out.append((np.abs(P).max(), np.abs(W).max(), tr, over))
    return np.max(out, axis=0)


def lqr_aug(R=50.0, q=(100.0, 1.0, 10.0, 1.0), qI=1.0):
    """compare_fix.lqr_K と同じ設計モデルに ∫θw を足した 5 状態の離散 LQR。戻り: ([θp, θ̇p, θw, θ̇w], kI)（V = K·x の符号）"""
    Mw, Mp, Rw, Rp, Ip, Iw, g = 0.026, 0.2122, 0.028, 0.0783, 0.00084, 1.0192e-5, 9.8   # 2026-11-11 電池 110mm 上
    n, Im, kt, kb, Rm = 64.8, 2.813e-7, 0.0018, 0.0024, 2.4
    al = (Mw + Mp) * Rw**2 + Mp * Rp**2 + Ip + Iw; be = Mp * Rw * Rp; ga = (Mw + Mp) * Rw**2 + Iw
    Mi = np.linalg.inv(np.array([[al + 2 * be, ga + be], [ga + be, ga + n**2 * Im]]))
    Dc, Bc = n**2 * kt * kb / Rm, n * kt / Rm
    A = np.zeros((4, 4)); A[0, 2] = A[1, 3] = 1
    A[2:, 0] = Mi[:, 0] * Mp * g * Rp; A[2:, 3] = -Mi[:, 1] * Dc
    B = np.zeros(4); B[2:] = Mi[:, 1] * Bc
    Ad, Bd = pk.c2d(A, B, T)
    Aa = np.eye(5); Aa[:4, :4] = Ad; Aa[4, 1] = T
    Ba = np.zeros((5, 1)); Ba[:4, 0] = Bd
    P = solve_discrete_are(Aa, Ba, np.diag(list(q) + [qI]), np.array([[R]]))
    K = -(Ba.T @ P @ Aa).ravel() / (R + (Ba.T @ P @ Ba).item())
    return K[[0, 2, 1, 3]], K[4]


def show(name, Kv, kI, dgain=0.0):
    z7, zs, nst, slow = zetas(Kv, kI, dgain)
    pP, pW, tr, ov = push(Kv, kI, dgain)
    print(f'{name:26s} z7 {z7:+.3f} zs {zs:+.2f} 不安定 {nst:2d}/66 最遅 {slow:5.1f}s | 突っつき 傾き {pP:4.1f}° 車輪 {pW:5.0f}° '
          f'±10°に戻る {tr:4.1f}s 行き過ぎ {ov:4.0f}° | K {np.round(Kv, 3)} kI {kI:.4f}', flush=True)


if __name__ == '__main__':
    print('突っつき: θ̇p に 0.6rad/s、b1.0、8s。今の設定は d̂ の補償 τ3 込み')
    show('今（積分なし・d̂ 補償 τ3）', K_NOW, 0.0, dgain=1.0)
    show('今（積分なし・補償なし）', K_NOW, 0.0)
    print('--- (a) 今の 4 ゲイン + kI（補償なし）')
    for kI in (0.02, 0.05, 0.1, 0.2, 0.4):
        show(f'(a) kI={kI}', K_NOW, kI)
    print('--- (b) 5 状態 LQR（Q=diag[100,1,10,1,qI], R=50）× 0.7（補償なし）')
    for qI in (0.1, 1, 10, 100):
        Kv, kI = lqr_aug(50, qI=qI)
        show(f'(b) qI={qI}', 0.7 * Kv, 0.7 * kI)
