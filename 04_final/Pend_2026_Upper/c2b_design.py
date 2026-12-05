# LQR 再設計 C2 やり直し: 合意した目標（2026-10-28）で K を直接最適化（ビルド不要）
#   目標: ① 細かい b0.5〜1.5・共振 10.5/13.5Hz・遅れ 0/3/5ms の 66 通りすべてで 4〜12Hz の最小 ζ ≥ +0.1、不安定 0
#         ② 4Hz 未満の振動の極（0.05Hz 以上）すべてで ζ ≥ 0.3（C3 の B の 0.32Hz・ζ0.15 を出さない）
#         ③ 押しの傾き・車輪 ≤ 今 kg0.7 の 1.2 倍、V の細かい揺れ（gy）≤ 今
#   評価は KF で制御、d̂ の補償 dc_g=1・τ1s（c1_check / c2_design と同じ）
#   最適化: ② ③ と全部安定を罰則にして ① の z7 を最大に（Nelder-Mead、log の空間、今 kg0.7・候補 A などから）
# 使い方: python c2b_design.py
import numpy as np
from scipy.optimize import minimize
import stab_kf as sk
import pend_kf as pk
import compare_fix as cf
import c2_design as c2

KF = c2.KF
FINE = [(fn, b, dl) for fn in (10.5, 13.5) for b in np.round(np.arange(0.5, 1.51, 0.1), 2) for dl in (0, 3, 5)]
K_A = np.array([17.2944, 2.1964, 0.0983, 0.2985])


def zetas(K, unc=FINE):
    """(z7 = 4〜12Hz の最小 ζ, zs = 0.05〜4Hz の振動の極の最小 ζ, 不安定な通りの数)"""
    sk.K = np.asarray(K, float)
    z7 = zs = 1.0; nst = 0
    for fn, b, dl in unc:
        sk.RESO = dict(fn=fn, zeta=0.25)
        F, G, H = sk.build('kf', b, 1.0, delay=dl, kf=KF, dgain=1.0, dtau=1.0)
        lam = np.linalg.eigvals(F + np.outer(G, H))
        nst += np.max(np.abs(lam)) >= 1
        s = np.log(lam.astype(complex)) / sk.T
        f = np.abs(s.imag) / (2 * np.pi)
        z = -s.real / np.maximum(np.abs(s), 1e-9)
        m7 = (f >= 4) & (f < 12); ms = (f >= 0.05) & (f < 4)
        if m7.any(): z7 = min(z7, z[m7].min())
        if ms.any(): zs = min(zs, z[ms].min())
    sk.K = pk.K_LQR; sk.RESO = dict(fn=13.5, zeta=0.25)
    return z7, zs, nst


def evaluate(K):
    z7, zs, nst = zetas(K)
    p = c2.push(K) / c2.P_NOW
    gy = cf.gyro_gain(np.asarray(K, float), 1.0, KF) / c2.GY_NOW
    return dict(z7=z7, zs=zs, nst=nst, pP=p[0], pW=p[1], pV=p[2], gy=gy, drift=K[0] / K[2])


def ok(r):
    return r['z7'] >= 0.1 and r['nst'] == 0 and r['zs'] >= 0.3 and r['pP'] <= 1.2 and r['pW'] <= 1.2 and r['gy'] <= 1.0


def fmt(name, K, r):
    return (f'{name:16s} {"合格" if ok(r) else "    "} z7 {r["z7"]:+.3f} zs {r["zs"]:+.2f} 不安定 {r["nst"]:2d}/66 | '
            f'押し 傾き {r["pP"]:.2f} 車輪 {r["pW"]:.2f} V {r["pV"]:.2f} | gy {r["gy"]:.2f} drift {r["drift"]:4.0f} | '
            f'K/今 {np.round(np.asarray(K) / c2.K_NOW, 3)}')


def optimize(K0, u0s):
    def cost(u):
        K = K0 * np.exp(u)
        z7, zs, nst = zetas(K)
        if nst:
            return 10 + nst
        p = c2.push(K) / c2.P_NOW
        gy = cf.gyro_gain(K, 1.0, KF) / c2.GY_NOW
        return (-z7 + 10 * max(0, 0.3 - zs) + 10 * max(0, p[0] - 1.2) + 10 * max(0, p[1] - 1.2)
                + 10 * max(0, gy - 1.0))
    best = None
    for u0 in u0s:
        res = minimize(cost, u0, method='Nelder-Mead', options=dict(xatol=1e-3, fatol=1e-4, maxiter=500))
        if best is None or res.fun < best.fun:
            best = res
    return K0 * np.exp(best.x)


if __name__ == '__main__':
    base = [('今 kg0.7', c2.K_NOW), ('A', K_A), ('kg0.6', 0.6 * pk.K_LQR), ('kg0.5', 0.5 * pk.K_LQR)]
    for nm, K in base:
        print(fmt(nm, K, evaluate(K)), flush=True)
    starts = [np.zeros(4), np.array([-0.1, -0.1, 0.0, 0.05]), np.array([-0.2, -0.3, 0.1, 0.0])]
    for nm, K0 in (('今 kg0.7 から', c2.K_NOW), ('A から', K_A)):
        K = optimize(K0, starts)
        print(fmt(f'最適（{nm}）', K, evaluate(K)), flush=True)
        print(f'   K（V = K·x、kg=1、motor.c は符号反転）= {np.round(K, 4)}', flush=True)
