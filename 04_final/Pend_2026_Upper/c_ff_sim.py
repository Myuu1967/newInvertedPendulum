# 前後の移動 C: 傾きのフィードフォワードを線形モデルで評価（ビルド不要）
#   目標の車輪の軌道 θw_ref(t) から、剛体モデル（b=1）を逆に解いて傾きの目標 θp_ref・θ̇p_ref と V_ff を作る
#     θ̈w = a40 θp + a43 θ̇w + b4 V で V を消す → θ̈p = p θp + q(t)、q = (a23 − b2 a43/b4) θ̇w + (b2/b4) θ̈w
#   比べる: none（今: θp_ref = 0）/ qs（準静的 θ̈p = 0: θp_ref = −q/p、今の時刻だけで決まる）/ exact（先読み付きの有界な解、上限の目安）
#     exact: θp = −1/(2λ) ∫ e^{−λ|t−τ|} q(τ) dτ（λ = √p）= qs を両側の指数窓で平均したもの
#   制御: V = Kv·(x̂ − x_ref) + V_ff + kI ∫(θ̂w − θw_ref)（qI1、KF・ノッチ入り 1ms）。摩擦なし。軌道は 5 次（今）と 7 次（躍度まで連続）
# 使い方: python c_ff_sim.py
import numpy as np
from scipy import signal
import pend_sim as ps
import pend_kf as pk

T = 0.001
KF = pk.design(T, *pk.Q_SEL)
KV = np.array([20.112, 2.592, 0.233, 0.338])   # qI1（V = Kv·x の形、motor.c の −kg·K）
KI = 0.098
A_MV = 0.05 / 0.028                           # 5cm [rad]
TM, TH = 2.0, 2.0
TEND = 4 * (TM + TH)

A0, B0 = ps.plant_c(b_scale=1.0)
b2, b4 = B0[2], B0[3]
P_ = A0[2, 0] - b2 / b4 * A0[3, 0]
Q_W = A0[2, 3] - b2 / b4 * A0[3, 3]
Q_A = b2 / b4
LAM = np.sqrt(P_)


def shape(u, order):
    """正規化した移動 s(u) と u による 1〜3 階微分"""
    if order == 5:
        s = u**3 * (10 - 15 * u + 6 * u**2)
        s1 = 30 * u**2 * (1 - u)**2
        s2 = 60 * u * (1 - u) * (1 - 2 * u)
        s3 = 60 * (1 - 6 * u + 6 * u**2)
    else:
        s = u**4 * (35 - 84 * u + 70 * u**2 - 20 * u**3)
        s1 = 140 * u**3 * (1 - u)**3
        s2 = 420 * u**2 * (1 - u)**2 * (1 - 2 * u)
        s3 = 840 * u * (1 - u) * (1 - 5 * u + 5 * u**2)
    return s, s1, s2, s3


def wheel_ref(order):
    """0 → +A → 0 → −A → 0（各 TM 秒の移動、TH 秒止まる）の θw, θ̇w, θ̈w, 躍度（前後に 1 周分の 0 を足して計算）"""
    POS = [0, 1, 0, -1, 0]
    t = np.arange(int(TEND / T)) * T
    out = np.zeros((4, len(t)))
    for k, tt in enumerate(t):
        seg = int(tt // (TM + TH)); r = tt - seg * (TM + TH)
        p0 = POS[seg] * A_MV; dp = (POS[seg + 1] - POS[seg]) * A_MV
        if r >= TM:
            out[:, k] = [p0 + dp, 0, 0, 0]
        else:
            s, s1, s2, s3 = shape(r / TM, order)
            out[:, k] = [p0 + dp * s, dp * s1 / TM, dp * s2 / TM**2, dp * s3 / TM**3]
    return t, out


def tilt_ref(w, mode):
    """傾きの目標 θp, θ̇p と V_ff"""
    th, om, al, je = w
    q = Q_W * om + Q_A * al
    if mode == 'none':
        return np.zeros_like(th), np.zeros_like(th), np.zeros_like(th)
    if mode == 'qs':
        tp = -q / P_
        tpd = -(Q_W * al + Q_A * je) / P_
    else:   # exact: 両側の指数窓（1 周の前後は 0 なので周期の端も問題なし）
        n = int(6 / LAM / T)
        ker = np.exp(-LAM * np.abs(np.arange(-n, n + 1) * T)) * T
        tp = -np.convolve(q, ker, mode='same') / (2 * LAM)
        tpd = np.gradient(tp, T)
    vff = (al - A0[3, 0] * tp - A0[3, 3] * om) / b4
    if mode == 'none':
        vff[:] = 0
    return tp, tpd, vff


def run(b, fn, order, mode, use_vff=True):
    t, w = wheel_ref(order)
    tp, tpd, vff = tilt_ref(w, mode)
    if not use_vff:
        vff = np.zeros_like(vff)
    A, B = ps.plant_c(b_scale=b, fn=fn, zeta=0.25)
    Ad, Bd = pk.c2d(A, B, T)
    bn, an = pk.notch(1 / T); Az, Bz, Cz, Dz = signal.tf2ss(bn, an)
    x = np.zeros(len(Bd)); z = np.zeros(len(Az)); xh = np.zeros(5); iw = 0.0
    n = len(t); P = np.zeros(n); W = np.zeros(n); V = np.zeros(n)
    for k in range(n):
        g = (Cz @ z).item() + Dz.item() * x[2]
        xf = xh + KF['L'] @ (np.array([x[1], g, x[0]]) - pk.C @ xh)
        ew = xf[1] - w[0, k]; iw += T * ew
        v = (KV[0] * (xf[0] - tp[k]) + KV[1] * (xf[2] - tpd[k]) + KV[2] * ew + KV[3] * (xf[3] - w[1, k])
             + KI * iw + vff[k])
        P[k], W[k], V[k] = x[0], x[1], v
        z = Az @ z + Bz[:, 0] * x[2]; xh = KF['Ad'] @ xf + KF['Bd'] * v; x = Ad @ x + Bd * v
    return t, np.degrees(P), np.degrees(W), np.degrees(w[0]), V, np.degrees(tp)


def metrics(t, P, W, R, V):
    e = W - R
    per = TM + TH; ovs = []
    for seg in range(4):
        a = int((seg * per + TM) / T); bb = int((seg + 1) * per / T)
        dirn = np.sign(R[a] - R[int(seg * per / T)])
        ovs.append((dirn * e[a - int(0.5 / T):bb]).max())   # 終点の 0.5s 前から止まり区間の終わりまでの先行の最大
    return np.abs(e).max(), np.sqrt(np.mean(e**2)), np.mean(ovs), np.abs(P).max(), np.abs(V).max()


if __name__ == '__main__':
    print(f"剛体モデル: p = {P_:.1f} (λ = {LAM:.2f} rad/s、先読みの目安 1/λ = {1 / LAM * 1000:.0f} ms)")
    print("評価: 1 周（0→+5cm→0→−5cm→0、T2s・止まり 2s）、fn 10.5/13.5 の悪い方。行き過ぎ = 終点の 0.5s 前〜止まり区間で車輪が目標より先に出た最大の平均")
    print(f"{'軌道':>4} {'FF':>6} {'Vff':>4} | " + " | ".join(f"b{b}: 誤差max/RMS 行き過ぎ 傾きmax Vmax" for b in (0.7, 1.0, 1.2)))
    for order in (5, 7):
        for mode, uv in (('none', False), ('qs', False), ('qs', True), ('exact', True)):
            cells = []
            for b in (0.7, 1.0, 1.2):
                ms = np.max([metrics(*run(b, fn, order, mode, uv)[:5]) for fn in (10.5, 13.5)], axis=0)
                cells.append(f"{ms[0]:5.1f}/{ms[1]:4.1f} {ms[2]:+5.1f} {ms[3]:4.2f} {ms[4]:4.2f}")
            print(f"{order:>4} {mode:>6} {'あり' if uv else 'なし':>4} | " + " | ".join(cells))
