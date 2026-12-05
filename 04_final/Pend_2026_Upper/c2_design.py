# LQR 再設計 C2: b・共振・遅れのばらつきに強い K を探す（ビルド不要）
#   評価: KF で制御、d̂ の補償 dc_g=1・τ1s（c1_check と同じ）
#     z7 = 4〜12Hz の最小 ζ（7Hz の余裕）、zs = 1〜4Hz の最小 ζ（遅い揺れの余裕）、nst = 全部の極が安定でない通りの数
#     合格の目安（C1、12 通り）: z7 > +0.05（今の kg0.7）、zs ≥ 0.3（kwd1.5 の転倒は 0.07）
#   ほかの指標: gy = ジャイロ → V のゲイン（20〜50Hz、V の細かい揺れの目安、今 = 1）、drift = K[0]/K[2]（今 188）、
#              押したときの応答（θ̇p に 0.3rad/s、fn10.5/13.5・b1.0 の悪い方）: 傾き・車輪・V の最大（今 = 1 の比）
#   2026-10-28 の結果:
#     1) LQR の格子（Q・R 2400 通り）は z7 が最良 −0.065 で今（+0.025）を超えない（剛体モデルの LQR では 7Hz の余裕が作れない）
#     2) K を直接最適化すると z7 は約 +0.3 まで上がるが、帯域だけ見るとゲインを下げすぎて全体が不安定になる → 全部の極の安定と押しの応答を条件に
#   最適化の範囲 WIDE: fn 10.5 / 13.5 × b 0.5 / 0.7 / 1.0 / 1.2 / 1.4 × 遅れ 0 / 3ms（12 通りに合わせすぎないため）
#   K は V = K·x の形（pk.K_LQR と同じ符号、kg = 1 として K に含める）
# 使い方: python c2_design.py
import numpy as np
from scipy.optimize import minimize
import stab_kf as sk
import pend_kf as pk
import compare_fix as cf
import c1_check as c1

KF = pk.design(sk.T, *pk.Q_SEL)
K_NOW = 0.7 * pk.K_LQR                 # 今の基準 kg0.7（kwd1.0）
GY_NOW = cf.gyro_gain(pk.K_LQR, 0.7, KF)
WIDE = [(fn, b, dl) for fn in (10.5, 13.5) for b in (0.5, 0.7, 1.0, 1.2, 1.4) for dl in (0, 3)]


def n_unstable(K, unc):
    sk.K = np.asarray(K, float); n = 0
    for fn, b, dl in unc:
        sk.RESO = dict(fn=fn, zeta=0.25)
        n += not sk.stable(*sk.build('kf', b, 1.0, delay=dl, kf=KF, dgain=1.0, dtau=1.0))
    sk.K = pk.K_LQR; sk.RESO = dict(fn=13.5, zeta=0.25)
    return n


def push(K, tend=3.0, v0=0.3):
    """θ̇p に v0 [rad/s] を与えたときの |θp|・|θw|・|V| の最大（fn10.5/13.5・b1.0 の大きい方）[deg, deg, V]"""
    sk.K = np.asarray(K, float); out = np.zeros(3)
    for fn in (10.5, 13.5):
        sk.RESO = dict(fn=fn, zeta=0.25)
        F, G, H = sk.build('kf', 1.0, 1.0, kf=KF, dgain=1.0, dtau=1.0)
        Fc = F + np.outer(G, H)
        s = np.zeros(len(G)); s[2] = v0
        m = np.zeros(3)
        for _ in range(int(tend / sk.T)):
            m = np.maximum(m, [abs(s[0]), abs(s[1]), abs(H @ s)])
            s = Fc @ s
        out = np.maximum(out, m)
    sk.K = pk.K_LQR; sk.RESO = dict(fn=13.5, zeta=0.25)
    return out * [180 / np.pi, 180 / np.pi, 1]


P_NOW = push(K_NOW)


def evalK(K, unc=cf.UNC, full=True):
    K = np.asarray(K, float)
    (zs, z7), _ = c1.zeta_min(K, 1.0, unc=unc, kf=KF)
    r = dict(z7=z7, zs=zs, nst=n_unstable(K, unc), gy=cf.gyro_gain(K, 1.0, KF) / GY_NOW, drift=K[0] / K[2])
    if full:
        p = push(K) / P_NOW
        r.update(pP=p[0], pW=p[1], pV=p[2])
    return r


def fmt(name, K, r):
    return (f'{name:22s} z7 {r["z7"]:+.3f} zs {r["zs"]:+.2f} 不安定 {r["nst"]:2d} | gy {r["gy"]:.2f} drift {r["drift"]:4.0f} '
            f'押し 傾き {r["pP"]:.2f} 車輪 {r["pW"]:.2f} V {r["pV"]:.2f} | K/今 {np.round(np.asarray(K) / K_NOW, 2)}')


def direct(zs_min, pP_max=1.2, gy_max=1.0, K0=K_NOW):
    """WIDE で z7 を最大に（全部安定、zs ≥ zs_min、押しの傾き ≤ pP_max 倍、gy ≤ gy_max は罰則）。K の各値を log で動かす"""
    def cost(u):
        K = K0 * np.exp(u)
        r = evalK(K, WIDE, full=False)
        if r['nst']:
            return 10 + r['nst']
        pP = push(K)[0] / P_NOW[0]
        return (-r['z7'] + 10 * max(0, zs_min - r['zs']) + 10 * max(0, r['gy'] - gy_max)
                + 10 * max(0, pP - pP_max))
    best = None
    for u0 in (np.zeros(4), np.array([-0.1, -0.1, 0, 0.1]), np.array([0, -0.2, 0.2, 0.1])):
        res = minimize(cost, u0, method='Nelder-Mead', options=dict(xatol=1e-3, fatol=1e-4, maxiter=600))
        if best is None or res.fun < best.fun:
            best = res
    return K0 * np.exp(best.x)


def check_wide(name, K):
    """細かい b（0.5〜1.5）・遅れ 0/3/5ms と、安定な b の範囲（遅れ 0）"""
    rows = []
    for dl in (0, 3, 5):
        unc = [(fn, b, dl) for fn in (10.5, 13.5) for b in np.round(np.arange(0.5, 1.51, 0.1), 2)]
        (zs, z7), _ = c1.zeta_min(np.asarray(K, float), 1.0, unc=unc, kf=KF)
        rows.append(f'{dl}ms z7 {z7:+.3f} zs {zs:+.2f} 不安定 {n_unstable(K, unc)}/{len(unc)}')
    ok = [b for b in np.round(np.arange(0.3, 2.51, 0.05), 2) if n_unstable(K, [(10.5, b, 0), (13.5, b, 0)]) == 0]
    rng = f'{min(ok):.2f}〜{max(ok):.2f}' if ok else 'なし'
    print(f'  {name:22s} 安定な b {rng} | ' + ' | '.join(rows))


if __name__ == '__main__':
    print('12 通り（compare_fix.UNC）での評価、押しの応答は今 kg0.7 を 1 とする比')
    print(f'  今 kg0.7 の押し: 傾き {P_NOW[0]:.2f}° 車輪 {P_NOW[1]:.1f}° V {P_NOW[2]:.2f}V')
    cands = [('今 kg0.7', K_NOW), ('kg0.7・kwd1.05', K_NOW * [1, 1, 1, 1.05]), ('kg1.0', pk.K_LQR)]
    for zmin in (0.3, 0.4, 0.47):
        for pmax in (1.2, 1.0):
            cands.append((f'最適 zs≥{zmin} 傾き≤{pmax}', direct(zmin, pmax)))
    for nm, K in cands:
        print(fmt(nm, K, evalK(K)))
    print('\n細かい b・遅れでの確認')
    for nm, K in cands:
        check_wide(nm, K)
    print('\nK の値（V = K·x、motor.c の K はこの符号を反転、kg=1）')
    for nm, K in cands:
        print(f'  {nm:22s} {np.round(K, 4)}')
