# 7Hz の振動の調査 Step 3: 摩擦を入れた非線形の時間シミュレーション（KF で制御 / MA70 で制御を同じ条件で比べる、ビルド不要）
#   機体: pend_sim の剛体（θp, θw = 車体に対する車輪の角度）＋入力の 2 次遅れ（13.5Hz ζ0.25）、モーターの効き b_scale
#   摩擦（車輪と車体の間、V に換算）: 静止 Vs・クーロン Vc（Karnopp: 止まっていて必要な摩擦が Vs 以内なら張り付く）、粘性はモデルの −1.8ω
#   センサ: エンコーダ 0.9° 刻み、ジャイロ 白色 σ_g、加速度の角度 = θp + 加速度の成分（Step 2 の回帰）＋白色
#   制御 1ms: kf … ノッチ → KF 更新 → V = kg·K·x̂ → 予測（ファームと同じ順） / ma … 相補フィルタ・MA70・差分 50ms＋MA70
#   V: 制限 ±4.6V、PWM オフセット（右 CCW 15 / CW 10 カウント ≈ 0.07 / 0.05V）を V の符号で足す
#   外乱: 5s ごとに機体を押す（θ̇p に ±push を与える）
#   追加の対策（Step 4 で比べる）: kg、damp（V に −damp·θ̂̇w を足す = 粘性の制動）、coul（V に coul·sgn(θ̂̇w) = クーロン摩擦の補償）
# 使い方: python fric_sim.py
import numpy as np
from scipy import signal
import pend_sim as ps
import pend_kf as pk

D2R = np.pi / 180
T, SUB = 0.001, 10
K = pk.K_LQR
FN, ZETA = 13.5, 0.25
M = np.array([[ps.alpha + 2 * ps.beta, ps.gamma + ps.beta], [ps.gamma + ps.beta, ps.gamma + ps.n**2 * ps.Im]])
Mi = np.linalg.inv(M)
ENC = 0.9 * D2R
PWM_OFF = (15 / 215.1, 10 / 210.9)   # V 換算（CCW, CW）
ACC = (-3.0e-3, -0.55e-3)


def sim(ctrl='kf', b=1.0, Vs=0.45, Vc=0.30, kg=1.0, damp=0.0, coul=0.0, tend=20.0, push=0.3, seed=0,
        sig_g=2.0 * D2R, sig_a=1.0 * D2R, kf=None, dc_g=0.0, dc_tau=1.0, dc_lim=0.3, q0=1.0, dist=0.0, kI=0.0, i_lim=1.0, ang_bias=(0.0, 0.0, 20.0)):
    """dc_g/dc_tau/dc_lim: d̂ のゆっくりした補償（motor.c と同じ、kf のみ）、q0: 初期の傾き [deg]、dist: 機体に入る一定の外乱 [V]（実機の d̂ 平均 約 −0.17V）（2026-10-28 C3 で追加）
    kI: ∫θ̂w の係数（V = K·x + kI·∫θ̂w、±i_lim [V] で制限、V 飽和中は積分を止める）、
    ang_bias = (b0, b1, Tb): 測った傾きのずれ [deg] = b0 + b1·sin(2πt/Tb)（bal のずれ・傾きの推定のゆっくりしたずれ）（2026-10-28 サーボ系 S1 で追加）"""
    rng = np.random.default_rng(seed)
    wn = 2 * np.pi * FN
    tq = b * ps.bV                     # V → トルク
    q = np.array([q0 * D2R, 0.0]); dcv = 0.0; iw = 0.0; qd = np.zeros(2); z = zd = 0.0
    stuck = True
    bn, an = pk.notch(1 / T); zi = np.zeros(max(len(an), len(bn)) - 1)
    if ctrl == 'kf':
        xh = np.zeros(5)
    N, Dw = 70, 50
    hP, hPd, hW, hWd = [np.zeros(N) for _ in range(4)]; encs = np.zeros(Dw + 1)
    Pc = q[0]
    n = int(tend / T)
    log = np.zeros((n, 5))   # t, V, θw, stuck, θp
    V = 0.0
    for k in range(n):
        t = k * T
        if push and k > 0 and k % 5000 == 0:
            qd[0] += push * (1 if (k // 5000) % 2 else -1)
        # ---- センサ ----
        enc = np.round(q[1] / ENC) * ENC
        qdd_p, qdd_w = acc_last if k else (0.0, 0.0)
        gyro = qd[0] + sig_g * rng.standard_normal()
        ang = q[0] + ACC[0] * qdd_p + ACC[1] * qdd_w + sig_a * rng.standard_normal()
        ang -= (ang_bias[0] + ang_bias[1] * np.sin(2 * np.pi * t / ang_bias[2])) * D2R
        # ---- 制御 ----
        if ctrl == 'kf':
            gn, zi = signal.lfilter(bn, an, [gyro], zi=zi)
            nu = np.array([enc, gn[0], ang]) - pk.C @ xh
            xf = xh + kf['L'] @ nu
            Vu = kg * (K[0] * xf[0] + K[1] * xf[2] + K[2] * xf[1] + K[3] * xf[3])
            wdh = xf[3]
        else:
            a = 0.49 / (0.49 + T)
            Pc = a * (Pc + gyro * T) + (1 - a) * ang
            encs = np.r_[enc, encs[:-1]]
            wd = (encs[0] - encs[Dw]) / (Dw * T)
            for h, v in ((hP, Pc), (hPd, gyro), (hW, enc), (hWd, wd)):
                h[1:] = h[:-1]; h[0] = v
            Vu = kg * (K[0] * hP.mean() + K[1] * hPd.mean() + K[2] * hW.mean() + K[3] * hWd.mean())
            wdh = hWd.mean()
        Vu += -damp * wdh + coul * np.sign(wdh)
        if ctrl == 'kf' and dc_g:
            dcv = float(np.clip(dcv + T / (dc_tau + T) * (xf[4] - dcv), -dc_lim, dc_lim))
            Vu -= dc_g * dcv
        if ctrl == 'kf' and kI:
            iw_new = iw + T * xf[1]
            if abs(Vu + float(np.clip(kI * iw_new, -i_lim, i_lim))) < 4.6:   # 飽和するなら積分を止める
                iw = iw_new
            Vu += float(np.clip(kI * iw, -i_lim, i_lim))
        Vu = float(np.clip(Vu, -4.6, 4.6))
        V = Vu + (PWM_OFF[0] if Vu > 0 else (-PWM_OFF[1] if Vu < 0 else 0.0)) + dist
        if ctrl == 'kf':
            xh = kf['Ad'] @ xf + kf['Bd'] * Vu
        # ---- 機体（0.1ms 刻み） ----
        h = T / SUB
        for _ in range(SUB):
            zdd = -2 * ZETA * wn * zd - wn**2 * (z - V)
            zd += zdd * h; z += zd * h
            Q = np.array([ps.Mp * ps.g * ps.Rp * q[0], -ps.cw * qd[1] + tq * z])
            if stuck:
                qdd_p_s = Q[0] / M[0, 0]                 # 車輪が車体に張り付いた 1 自由度
                need = Q[1] - M[1, 0] * qdd_p_s          # 張り付きに要る摩擦トルク
                if abs(need) <= tq * Vs:
                    qdd = np.array([qdd_p_s, 0.0]); qd[1] = 0.0
                else:
                    stuck = False
            if not stuck:
                Qf = Q.copy(); Qf[1] -= tq * Vc * np.sign(qd[1] if qd[1] != 0 else Q[1])
                qdd = Mi @ Qf
                wnew = qd[1] + qdd[1] * h
                if qd[1] != 0 and np.sign(wnew) != np.sign(qd[1]):   # 速度が 0 を横切った → 張り付き判定へ
                    wnew = 0.0; stuck = True
                qd[1] = wnew
            qd[0] += qdd[0] * h
            q += qd * h
        acc_last = (qdd[0], qdd[1])
        log[k] = (t, Vu, q[1], stuck, q[0])
        if abs(q[0]) > 30 * D2R:
            return log[:k + 1], True
    return log, False


def metrics(log, fell, t0=2.0):
    t, V, thw, st, thp = log.T
    m = t >= t0
    b, a = signal.butter(2, [5, 10], 'band', fs=1 / T)
    v7 = signal.filtfilt(b, a, V)[m] if m.sum() > 50 else np.zeros(1)
    win = int(1 / T); osc = [np.sqrt(np.mean(v7[i:i + win]**2)) > 0.3 for i in range(0, len(v7) - win, win)]
    return dict(fell=fell, v7=np.sqrt(np.mean(v7**2)), osc=100 * np.mean(osc) if osc else 0,
                stuck=100 * st[m].mean(), P=np.std(thp[m]) / D2R, dV=np.mean(np.abs(np.diff(V[m]))))


def show(name, r):
    print(f'{name:38s} | {"転倒" if r["fell"] else "    "} V 5〜10Hz RMS {r["v7"]:.2f}V  振動の窓 {r["osc"]:3.0f}%  '
          f'張り付き {r["stuck"]:3.0f}%  P σ {r["P"]:.2f}°  |ΔV| {r["dV"]:.3f}')


if __name__ == '__main__':
    kf = pk.design(T, *pk.Q_SEL)
    for b in (0.7, 1.0):
        print(f'\n===== b×{b}（摩擦 静止 0.45 / クーロン 0.30V、5s ごとに押す）')
        for ctrl in ('kf', 'ma'):
            for Vs, Vc, memo in ((0.45, 0.30, '摩擦あり'), (0.0, 0.0, '摩擦なし')):
                show(f'{ctrl:2s} {memo}', metrics(*sim(ctrl, b, Vs, Vc, kf=kf)))
