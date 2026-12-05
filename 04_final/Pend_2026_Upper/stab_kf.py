# 7Hz の振動の調査 Step 1: KF を含めた閉ループの線形の安定解析（1ms 離散、共振入りモデル、ビルド不要）
#   制御の 3 通り: kf … 全体 KF（kf_gain.h と同じ設計: KF のモデル b×0.7）の推定で LQR（今のファーム kf=1）
#                   ma … MA70 の処理（P・W MA70、Pd MA70、Wd 50ms 差分＋MA70）で LQR（kf=0）
#                   ideal … 真の状態で LQR（推定器の影響を切り分ける基準）
#   実機側（plant）: pend_sim.plant_c（剛体＋入力の 2 次遅れ 13.5Hz ζ0.25）の b を b_scale 倍で振る（KF の中のモデルは 0.7 のまま）
#   指標: 3〜20Hz で減衰が最も小さい極（周波数・増加率・ζ）、安定な b の範囲（kg 固定）、
#         入力でループを切った |1+L| の最小（ベクトル余裕。小さいほど余裕なし）とその周波数、遅れの余裕（1ms 刻み）
# 使い方: python stab_kf.py
import numpy as np
from scipy import signal
import pend_sim as ps
import pend_kf as pk

T = 0.001
K = pk.K_LQR                     # [θp, θ̇p, θw, θ̇w] の係数（rad）、V = kg·K·x
RESO = dict(fn=13.5, zeta=0.25)


def build(ctrl, b, kg, delay=0, kf=None, acc=(0.0, 0.0), dgain=0.0, dtau=0.0):
    """acc = (c_p, c_w): 加速度の角度 = θp + c_p·θ̈p + c_w·θ̈w（実機は加速度を拾う。Step 2 の回帰で約 (−3.0e-3, −0.55e-3) s²）
    開ループ s+ = F s + G u, y = H s（u = 実機への入力 V、y = 制御が出す V）。閉ループは u = y"""
    A, B = ps.plant_c(b_scale=b, **RESO)
    Ad, Bd = pk.c2d(A, B, T)
    nx = len(Bd)
    if ctrl == 'kf':
        bn, an = pk.notch(1 / T)
        Az, Bz, Cz, Dz = signal.tf2ss(bn, an)
        nc = len(Az) + 5 + (1 if dtau else 0)   # dtau > 0: d̂ を時定数 dtau [s] の一次遅れに通してから引く
    elif ctrl == 'ma':
        N = D = 70; Dw = 50
        nP, nPd, nW, nWd = N - 1, N - 1, max(N - 1, Dw), N - 1
        oc = np.cumsum([0, nP, nPd, nW])
        nc = oc[-1] + nWd
    else:
        nc = 0
    dim = nx + nc + delay

    def ctrl_out(x, c):
        """制御器の状態 c と実機の状態 x（センサ）→ (V, 制御器の次の状態を作る関数)"""
        if ctrl == 'kf':
            z, xh = c[:len(Az)], c[len(Az):len(Az) + 5]
            dl = c[-1] if dtau else 0.0
            g = (Cz @ z).item() + Dz.item() * x[2]
            xdd = A @ x   # 共振入りでは入力は z を通るので θ̈ に直接は入らない
            nu = np.array([x[1], g, x[0] + acc[0] * xdd[2] + acc[1] * xdd[3]]) - pk.C @ xh
            xf = xh + kf['L'] @ nu
            V = kg * (K[0] * xf[0] + K[1] * xf[2] + K[2] * xf[1] + K[3] * xf[3]) - dgain * (dl if dtau else xf[4])   # dgain: 外乱の推定 d̂ を引く割合
            dn = [dl + T / dtau * (xf[4] - dl)] if dtau else []
            return V, lambda V: np.concatenate([Az @ z + Bz[:, 0] * x[2], kf['Ad'] @ xf + kf['Bd'] * V, dn])
        if ctrl == 'ma':
            hP, hPd, hW, hWd = c[oc[0]:oc[1]], c[oc[1]:oc[2]], c[oc[2]:oc[3]], c[oc[3]:]
            th, thw, thd = x[0], x[1], x[2]
            P = (th + hP.sum()) / N
            Pd = (thd + hPd.sum()) / N
            W = (thw + hW[:N - 1].sum()) / N
            wd = (thw - hW[Dw - 1]) / (Dw * T)
            Wd = (wd + hWd.sum()) / N
            V = kg * (K[0] * P + K[1] * Pd + K[2] * W + K[3] * Wd)
            sh = lambda h, v: np.concatenate([[v], h[:-1]])
            return V, lambda V: np.concatenate([sh(hP, th), sh(hPd, thd), sh(hW, thw), sh(hWd, wd)])
        V = kg * (K[0] * x[0] + K[1] * x[2] + K[2] * x[1] + K[3] * x[3])
        return V, lambda V: np.zeros(0)

    def step(s, u):
        x, c, q = s[:nx], s[nx:nx + nc], s[nx + nc:]
        V, cnext = ctrl_out(x, c)
        y = q[-1] if delay else V
        qn = np.concatenate([[V], q[:-1]]) if delay else q
        return np.concatenate([Ad @ x + Bd * u, cnext(V), qn]), y

    F = np.column_stack([step(e, 0)[0] for e in np.eye(dim)])
    G = step(np.zeros(dim), 1)[0]
    H = np.array([step(e, 0)[1] for e in np.eye(dim)])
    return F, G, H


def poles(F, G, H):
    lam = np.linalg.eigvals(F + np.outer(G, H))
    s = np.log(lam.astype(complex)) / T
    f = np.abs(s.imag) / (2 * np.pi)
    return s, f


def worst_osc(s, f, lo=3, hi=20):
    m = (f >= lo) & (f <= hi)
    i = np.flatnonzero(m)[np.argmax(s.real[m])]
    return f[i], s.real[i], -s.real[i] / abs(s[i])


def stable(F, G, H):
    return np.max(np.abs(np.linalg.eigvals(F + np.outer(G, H)))) < 1


def mod_margin(F, G, H, fr=np.logspace(-1, np.log10(200), 600)):
    I = np.eye(len(G))
    rd = np.array([abs(1 - H @ np.linalg.solve(np.exp(2j * np.pi * fk * T) * I - F, G)) for fk in fr])
    i = np.argmin(rd)
    return rd[i], fr[i]


def b_range(ctrl, kg, kf, bs=np.round(np.arange(0.2, 3.01, 0.05), 2)):
    ok = [b for b in bs if stable(*build(ctrl, b, kg, kf=kf))]
    return f'{min(ok):.2f}〜{max(ok):.2f}' if ok else 'なし'


def delay_margin(ctrl, b, kg, kf, nmax=40):
    for d in range(nmax + 1):
        if not stable(*build(ctrl, b, kg, delay=d, kf=kf)):
            return d - 1
    return nmax


if __name__ == '__main__':
    kf = pk.design(T, *pk.Q_SEL)
    names = dict(kf='KF（今 kf=1）', ma='MA70（kf=0）', ideal='理想（真の状態）')
    for kg in (1.0, 0.9):
        print(f'\n===== kg={kg}   3〜20Hz で減衰が最も小さい極: 周波数 / 増加率[1/s]（正 = 不安定）/ ζ、|1+L| 最小 @周波数、遅れの余裕')
        for ctrl in ('kf', 'ma', 'ideal'):
            print(f'--- {names[ctrl]}   安定な b: {b_range(ctrl, kg, kf)}')
            for b in (0.5, 0.7, 1.0, 1.2, 1.4, 1.6):
                F, G, H = build(ctrl, b, kg, kf=kf)
                s, f = poles(F, G, H)
                fo, so, zo = worst_osc(s, f)
                mm, fm = mod_margin(F, G, H)
                dm = delay_margin(ctrl, b, kg, kf) if b in (0.7, 1.0, 1.4) else None
                print(f'  b×{b:.1f}: {fo:5.2f}Hz {so:+7.2f} ζ{zo:+.3f} | |1+L|min {mm:.2f} @{fm:5.2f}Hz'
                      + (f' | 遅れの余裕 {dm}ms' if dm is not None else ''))
