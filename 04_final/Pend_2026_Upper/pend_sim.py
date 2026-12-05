# Pend_2026 の閉ループ（離散時間・線形）: 実機と同じ前処理（P・W MA70ms、Pd MA pd_ma、Wd 50ms 差分＋MA70ms、V は ZOH）で
# 閉ループの極を求め、不安定な極の周波数を実機の振動と比べる。飽和があるので実機は発散せずその周波数で振動が続く想定
#   rigid: 剛体（stateEquation.py の機体＋低速同定モーター −1.8ω+73V）
#   reso : rigid の b を b_scale 倍＋入力に 2 次遅れ（fn, ζ）。2026-10-18 掃引（202513, 1.0V）の当てはめ b 0.7・13.5Hz・ζ0.25
# 使い方: python pend_sim.py
import numpy as np
from scipy.linalg import expm

# 2026-11-11 Pend_2026_Upper: 電池ボックスを 110mm 上へ（Rp 0.0561→0.0783、Ip 0.472e-3→0.84e-3、見積もり。DEVLOG 参照）
Mw, Mp, Rw, Rp, Ip, Iw, g = 0.026, 0.2122, 0.028, 0.0783, 0.00084, 1.0192e-5, 9.8
n, Im = 64.8, 2.813e-7
alpha = (Mw + Mp) * Rw**2 + Mp * Rp**2 + Ip + Iw
beta = Mp * Rw * Rp
gamma = (Mw + Mp) * Rw**2 + Iw
Jf = gamma + n**2 * Im
bV, cw = 73 * Jf, 1.8 * Jf
K = np.array([37.0, 4.85, 0.316, 0.617])   # V = kg·(K0 θp + K1 θ̇p + K2 θw + K3 θ̇w)（rad, motor.c の −K と同じ）


def plant_c(b_scale=1.0, fn=None, zeta=0.25):
    """連続時間 x = [θp, θw, θ̇p, θ̇w, (z, ż)]、入力 V"""
    M = np.array([[alpha + 2 * beta, gamma + beta], [gamma + beta, gamma + n**2 * Im]])
    Mi = np.linalg.inv(M)
    A = np.zeros((4, 4)); A[0, 2] = A[1, 3] = 1
    A[2:, 0] = Mi @ [Mp * g * Rp, 0]
    A[2:, 3] = Mi @ [0, -cw]
    Bt = Mi @ [0, b_scale * bV]          # トルク入力（V あたり）
    if fn is None:
        B = np.zeros(4); B[2:] = Bt
        return A, B
    wn = 2 * np.pi * fn                  # 入力の 2 次遅れ: z̈ = −2ζωn ż − ωn² z + ωn² V、トルクは z に比例
    A6 = np.zeros((6, 6)); A6[:4, :4] = A
    A6[2:4, 4] = Bt
    A6[4, 5] = 1; A6[5, 4] = -wn**2; A6[5, 5] = -2 * zeta * wn
    B6 = np.zeros(6); B6[5] = wn**2
    return A6, B6


def closed_loop(T, kg, pd_ms, model):
    A, B = plant_c(**model)
    nx = len(B)
    E = expm(np.block([[A, B[:, None]], [np.zeros((1, nx + 1))]]) * T)
    Ad, Bd = E[:nx, :nx], E[:nx, nx]
    N = round(0.070 / T)                 # MA 70ms
    Npd = max(1, round(pd_ms / 1000 / T))
    D = round(0.050 / T)                 # Wd の差分 50ms
    # 状態: x, θp の過去 N−1, θ̇p の過去 Npd−1, θw の過去 max(N−1, D), Wd 生の過去 N−1
    nP, nPd, nW, nWd = N - 1, Npd - 1, max(N - 1, D), N - 1
    o = np.cumsum([0, nx, nP, nPd, nW])
    dim = o[-1] + nWd

    def step(s):
        x = s[:nx]; hP = s[o[1]:o[2]]; hPd = s[o[2]:o[3]]; hW = s[o[3]:o[4]]; hWd = s[o[4]:]
        th, thw, thd = x[0], x[1], x[2]
        P = (th + hP.sum()) / N
        Pd = (thd + hPd.sum()) / Npd
        W = (thw + hW[:N - 1].sum()) / N
        wd = (thw - hW[D - 1]) / (D * T)
        Wd = (wd + hWd.sum()) / N
        V = kg * (K[0] * P + K[1] * Pd + K[2] * W + K[3] * Wd)
        xn = Ad @ x + Bd * V
        sh = lambda h, v: np.concatenate([[v], h[:-1]]) if len(h) else h
        return np.concatenate([xn, sh(hP, th), sh(hPd, thd), sh(hW, thw), sh(hWd, wd)])

    Acl = np.column_stack([step(e) for e in np.eye(dim)])
    lam = np.linalg.eigvals(Acl)
    sig = np.log(np.abs(lam)) / T                 # 連続時間に直した増加率 [1/s]（正 = 不安定）
    f = np.abs(np.angle(lam)) / (2 * np.pi * T)
    osc = f > 1.0                                 # 1Hz 以上の振動する極のうち最も不安定なもの
    i = np.flatnonzero(osc)[np.argmax(sig[osc])]
    return sig[i], f[i], sig.max()


def kg_limit(T, pd_ms, model):
    """安定な kg の上限（0.3〜3 で探索）"""
    lo, hi = 0.3, 3.0
    st = lambda kg: closed_loop(T, kg, pd_ms, model)[2] < 0
    if not st(lo):
        return None
    if st(hi):
        return hi
    for _ in range(20):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if st(mid) else (lo, mid)
    return lo


MODELS = {
    'rigid': dict(),
    'reso': dict(b_scale=0.7, fn=13.5, zeta=0.25),
}
CASES = [   # (名前, T, kg, pd_ms, 実機)
    ('10ms kg0.85 pd70', 0.010, 0.85, 70, '6.4Hz 持続（同期後 201528/202513）、境目（0.8 弱い・0.9 育つ、非同期時）'),
    ('10ms kg0.90 pd70', 0.010, 0.90, 70, '5.3Hz が5秒で育つ（非同期, 222355）'),
    ('1ms  kg0.85 pd70', 0.001, 0.85, 70, '6.2〜6.5Hz 持続（230531/230705）'),
    ('1ms  kg0.90 pd15', 0.001, 0.90, 15, '10.2Hz・V飽和40%・転倒（230810）'),
    ('1ms  kg1.00 pd10', 0.001, 1.00, 10, '10.4Hz・V飽和38%・転倒（230926）'),
]

if __name__ == '__main__':
    for mname, m in MODELS.items():
        print(f'\n=== {mname} {m}')
        print(f'{"条件":18s} | 振動する極: 増加率[1/s] 周波数 | 全体 | kg 上限 | 実機')
        for name, T, kg, pd, real in CASES:
            r, f, rmax = closed_loop(T, kg, pd, m)
            kl = kg_limit(T, pd, m)
            print(f'{name:18s} | {r:+7.2f} {f:6.2f}Hz | {"不安定" if rmax >= 0 else "安定  "} | {"<0.3" if kl is None else f"{kl:.2f}":>6s} | {real}')
