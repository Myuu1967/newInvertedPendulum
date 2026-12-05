# LQR 再設計 C1: 今の線形モデル（KF で制御、1ms、共振入り、d̂ の補償 dc_g=1・τ1s）が 2026-10-28 の kwd の実機を再現するか（ビルド不要）
#   実機（各 1 本）: kg1.0/kwd1.0 7Hz 強い（V 5〜10Hz 1.47V）、kg1.0/kwd1.3 7Hz 約 1/3（0.51V）、
#         kg1.0/kwd1.5 約 2Hz・±8° の揺れが育ち V 飽和で 1.75s 転倒、kg0.9/kwd1.15 7Hz 弱め（0.23V）、kg0.7/kwd1.05 7Hz なし（0.10V）
#   実機のばらつき: compare_fix.UNC（共振 fn 10.5 / 13.5Hz × b 0.7 / 1.0 / 1.2 × 遅れ 0 / 3ms の 12 通り）
#   指標: 帯域ごと（遅い 1〜4Hz / 7Hz 付近 4〜12Hz）の極の最小の減衰比 ζ（12 通りの最悪）と不安定な数
#   結果: 4〜12Hz の ζmin ≥ 0 は kg0.7 の 2 条件だけ（実機で 7Hz なし）、1〜4Hz の ζmin は kwd1.5 だけ 0.07（実機で転倒、他は ≥ 0.38）
#         → C2 の合格の目安: 4〜12Hz の ζmin を kg0.7（+0.05）より大きく、1〜4Hz の ζmin ≥ 0.3
#   遅い揺れ: b が小さいと 3.6〜3.9Hz の極が kwd で減衰を失う（b×0.7: kwd1.5 で ζ0.13、1.8 で不安定）。
#         V が飽和すると実効の b が下がるので大きく揺れるとこの極が効く（fric_sim の時間シミュでは kwd1.8 で 2〜3Hz の揺れ・転倒、モデルは実機より楽観的）
# 使い方: python c1_check.py
import numpy as np
import stab_kf as sk
import pend_kf as pk
import compare_fix as cf

COND = [(1.0, 1.0, '7Hz 強い 1.47V'), (1.0, 1.3, '7Hz 0.51V'), (1.0, 1.5, '2Hz で転倒'),
        (0.9, 1.15, '7Hz 0.23V'), (0.7, 1.05, '7Hz なし 0.10V'), (0.7, 1.0, '（基準）'), (0.8, 1.0, '10/24 7Hz 少し')]
BANDS = [(1.0, 4.0), (4.0, 12.0)]


def zeta_min(K, kg, unc=cf.UNC, kf=None, dgain=1.0, dtau=1.0):
    """帯域ごとの (最小 ζ, 不安定な通りの数)"""
    sk.K = K
    zs = [1.0] * len(BANDS); nun = [0] * len(BANDS)
    for fn, b, dl in unc:
        sk.RESO = dict(fn=fn, zeta=0.25)
        F, G, H = sk.build('kf', b, kg, delay=dl, kf=kf, dgain=dgain, dtau=dtau)
        s, f = sk.poles(F, G, H)
        for j, (lo, hi) in enumerate(BANDS):
            m = (f >= lo) & (f < hi)
            if m.any():
                z = (-s.real[m] / np.abs(s[m])).min()
                zs[j] = min(zs[j], z); nun[j] += z < 0
    sk.K = pk.K_LQR; sk.RESO = dict(fn=13.5, zeta=0.25)
    return zs, nun


if __name__ == '__main__':
    kf = pk.design(sk.T, *pk.Q_SEL)
    print(f'12 通りの最小 ζ（負 = 不安定）')
    print(f'{"kg":>4} {"kwd":>5} | 1〜4Hz ζmin 不安定 | 4〜12Hz ζmin 不安定 | 実機')
    for kg, kwd, real in COND:
        K = pk.K_LQR.copy(); K[3] *= kwd
        zs, nun = zeta_min(K, kg, kf=kf)
        print(f'{kg:4.1f} {kwd:5.2f} | {zs[0]:+.2f} {nun[0]:2d}/12 | {zs[1]:+.2f} {nun[1]:2d}/12 | {real}')
