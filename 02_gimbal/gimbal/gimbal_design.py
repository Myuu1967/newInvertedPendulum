#!/usr/bin/env python3
"""
gimbal_design.py  -  ジンバル（車輪角 = −振子の傾き）の状態フィードバック設計

モデル（vel_ctrl / wheel_ident で同定、3状態KF と同じ）:
    θ̇ = ω,  ω̇ = −a ω + b (u + d),  ḋ = 0      a = 1.8, b = 73, u = V − Vf·sgn ω（Karnopp, Vf=0.30, 静止 0.45V）
制御則（1ms 周期）:
    V = k1 (θ_ref − θ̂) + k2 (ω_ref − ω̂) + a·ω_ref/b − d̂ + Vc
      θ_ref = −(P − P0) + W0（IMU 10ms 毎に更新、間は θ_ref += ω_ref·T）,  ω_ref = −Pd
      Vc: クーロン摩擦の補償（KF のモデルは摩擦を Karnopp で持つので、制御側でも同じ量を足す）
    θ̂, ω̂, d̂: vel_ctrl の3状態KF（qc=1, qd=0.1 → L=[0.1282, 8.794, 2.059]）

1. 今の位置PD（10ms, kp4/kd0.2, Wd 55ms 遅れ）の線形解析 → 実機の発振（約21rad/s）の再現
2. LQR: 重みごとの K・閉ループ極
3. 安定余裕（KF をループに入れた線形系）: b の倍率・入力遅れの許容
4. 非線形シミュ（摩擦・0.9°量子化・IMU 10ms/MA7・電圧上限）: 手の動きを模擬して比較

Usage: python gimbal_design.py
"""

import os
import sys
import numpy as np
from scipy.linalg import solve_discrete_are

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "vel_ctrl"))
from kf3_design import steady_gain3  # noqa: E402

A, B = 1.8, 73.0          # ω̇ = −A ω + B (u + d)
VF, VS = 0.30, 0.45       # クーロン摩擦・静止摩擦 [V]
WS = 0.5                  # KF の張り付き判定速度 [rad/s]（vel_ctrl と同じ）
T = 0.001                 # 制御周期 [s]
TI = 0.01                 # IMU 周期 [s]
Q_ENC = np.radians(0.9)   # エンコーダ1カウント [rad]
VLIM = 3.0
L3, _ = steady_gain3(1.0, 0.1)


def plant_d(T, bs=1.0):
    """[θ, ω] の ZOH 離散化（入力 u+d）"""
    a22 = np.exp(-A * T)
    a12 = (1 - a22) / A
    b = B * bs
    return np.array([[1, a12], [0, a22]]), np.array([b / A * (T - a12), b * a12])


# ---------------------------------------------------------------- 1. 今の位置PD
def pd_radius(kp, kd, ki, bs=1.0):
    """10ms 位置PD（W: MA7、Wd: 5サンプル差分+MA7）の閉ループ最大固有値と振動数"""
    Ap, Bp = plant_d(TI, bs)
    nb = 12
    n = 2 + nb + 1

    def step(x):
        h, I = x[2:2 + nb], x[-1]
        e = -h[:7].mean()
        ed = -np.mean([(h[j] - h[j + 5]) / 0.05 for j in range(7)])
        V = kp * e + kd * ed + I
        xn = np.zeros(n)
        xn[:2] = Ap @ x[:2] + Bp * V
        xn[2] = xn[0]
        xn[3:2 + nb] = h[:-1]
        xn[-1] = I + TI * ki * e
        return xn

    M = np.column_stack([step(np.eye(n)[i]) for i in range(n)])
    z = np.linalg.eigvals(M)
    i = np.argmax(np.abs(z))
    return abs(z[i]), abs(np.angle(z[i])) / TI


# ---------------------------------------------------------------- 2. LQR
def lqr(th_max, w_max, v_max):
    Ad, Bd = plant_d(T)
    Q = np.diag([1 / th_max**2, 1 / w_max**2])
    R = np.array([[1 / v_max**2]])
    P = solve_discrete_are(Ad, Bd[:, None], Q, R)
    K = np.linalg.solve(R + Bd[None, :] @ P @ Bd[:, None], Bd[None, :] @ P @ Ad).ravel()
    z = np.linalg.eigvals(Ad - np.outer(Bd, K))
    return K, z


def poles_s(z, T=T):
    return np.log(z.astype(complex)) / T


# ---------------------------------------------------------------- 3. 安定余裕（線形、KF 込み）
def loop_radius(K, bs=1.0, nd=0, use_d=True):
    """真のプラント b×bs、入力遅れ nd 周期。KF は公称モデル（摩擦なしの線形）。V = −K x̂ − d̂"""
    Ap, Bp = plant_d(T, bs)
    Am, Bm = plant_d(T)
    Ak = np.array([[Am[0, 0], Am[0, 1], Bm[0]], [0, Am[1, 1], Bm[1]], [0, 0, 1]])
    Bk = np.array([Bm[0], Bm[1], 0.0])
    n = 2 + 3 + nd + 1   # x(2), x̂(3), 遅れバッファ nd, 前回の V（KF の予測に使う）

    def step(s):
        x, xh, buf, Vprev = s[:2], s[2:5], s[5:5 + nd], s[-1]
        # 計測 → KF 更新（予測は前回の V で）
        xm = Ak @ xh + Bk * Vprev
        y = x[0]
        xh_n = xm + L3 * (y - xm[0])
        V = -K @ xh_n[:2] - (xh_n[2] if use_d else 0.0)
        Vapp = buf[-1] if nd else V
        xn = Ap @ x + Bp * Vapp
        out = np.zeros(n)
        out[:2] = xn
        out[2:5] = xh_n
        if nd:
            out[5] = V
            out[6:5 + nd] = buf[:-1]
        out[-1] = V
        return out

    M = np.column_stack([step(np.eye(n)[i]) for i in range(n)])
    return np.max(np.abs(np.linalg.eigvals(M)))


def margins(K):
    bmax = next((bs for bs in np.arange(1.0, 20.01, 0.1) if loop_radius(K, bs) >= 1.0), np.inf)
    bmin = next((bs for bs in np.arange(1.0, 0.0, -0.05) if loop_radius(K, bs) >= 1.0), 0.0)
    dmax = next((nd for nd in range(0, 200) if loop_radius(K, 1.0, nd) >= 1.0), np.inf)
    return bmin, bmax, dmax


# ---------------------------------------------------------------- 4. 非線形シミュ
class KF3:
    """vel_ctrl の kf3_update / kf3_set_input と同じ"""
    def __init__(self):
        a22 = np.exp(-A * T)
        self.a12, self.a22 = (1 - a22) / A, a22
        self.b1, self.b2 = B / A * (T - self.a12), B * self.a12
        self.th = self.w = self.d = self.u = 0.0
        self.stick = True

    def update(self, y):
        if self.stick:
            thm, wm = self.th, 0.0
        else:
            ue = self.u + self.d
            thm = self.th + self.a12 * self.w + self.b1 * ue
            wm = self.a22 * self.w + self.b2 * ue
        e = y - thm
        self.th, self.w, self.d = thm + L3[0] * e, wm + L3[1] * e, self.d + L3[2] * e

    def set_input(self, v):
        vd = v + self.d
        if abs(self.w) >= WS:
            self.stick, self.u = False, v - VF * np.sign(self.w)
        elif abs(vd) <= VF:
            self.stick, self.u = True, 0.0
        else:
            self.stick, self.u = False, v - VF * np.sign(vd)


def hand(kind, t):
    """手で持った振子の傾き P(t) [rad]（P0 からの変化）"""
    if kind == "sine0.5Hz±15°":
        return np.radians(15) * np.sin(2 * np.pi * 0.5 * t)
    if kind == "sine2Hz±5°":
        return np.radians(5) * np.sin(2 * np.pi * 2 * t)
    if kind == "ramp10°/s→hold":
        return np.radians(10) * np.clip(t - 0.5, 0, 2)
    if kind == "slow2°/s":
        return np.radians(2) * t
    if kind == "5°→hold":
        return np.radians(5) * np.clip((t - 0.5) / 0.2, 0, 1)
    if kind.startswith("prof"):      # gimbal.c の prof=1〜4（目標 ref = −P）
        return -np.radians(prof_one(int(kind[4:]), t)[0])
    raise ValueError(kind)


PROF_LEN = {1: 8.0, 2: 4.0, 3: 8.0, 4: 12.0}
PROF_NAME = {1: "正弦0.5Hz±15°", 2: "正弦2Hz±5°", 3: "ランプ10°/s→保持", 4: "三角2°/s±6°"}


def prof_one(p, t):
    """gimbal.c の prof_one と同じ: プロファイル p の目標 [deg]、速度 [deg/s]、加速度 [deg/s²]（速度の段差は 0 扱い）"""
    tp = 2 * np.pi
    if p == 1:
        w0 = tp * 0.5
        return 15 * np.sin(w0 * t), 15 * w0 * np.cos(w0 * t), -15 * w0 * w0 * np.sin(w0 * t)
    if p == 2:
        w0 = tp * 2
        return 5 * np.sin(w0 * t), 5 * w0 * np.cos(w0 * t), -5 * w0 * w0 * np.sin(w0 * t)
    if p == 3:
        if t < 0.5: return 0.0, 0.0, 0.0
        if t < 2.5: return 10 * (t - 0.5), 10.0, 0.0
        if t < 4.5: return 20.0, 0.0, 0.0
        if t < 6.5: return 20 - 10 * (t - 4.5), -10.0, 0.0
        return 0.0, 0.0, 0.0
    if p == 4:
        if t < 3: return 2 * t, 2.0, 0.0
        if t < 9: return 6 - 2 * (t - 3), -2.0, 0.0
        return -6 + 2 * (t - 9), 2.0, 0.0
    return 0.0, 0.0, 0.0
    if p == 4:
        if t < 3: return 2 * t, 2.0
        if t < 9: return 6 - 2 * (t - 3), -2.0
        return -6 + 2 * (t - 9), 2.0
    return 0.0, 0.0


def sim(ctrl, kind, Tend=4.0, bs=1.0, comp="sat", seed=0, imu_ms=10, ma=7, return_log=False, direct=False):
    """ctrl: ('sf', K) 状態フィードバック1ms / ('pd', kp, kd, ki) 今の10ms位置PD
    imu_ms: IMU の読み取り周期 [ms]、ma: P・Pd の移動平均点数（遅れ ≈ (ma−1)/2 × imu_ms）"""
    rng = np.random.default_rng(seed)
    h = 1e-4
    nsub = int(T / h)
    th = w = 0.0
    kf = KF3()
    I = 0.0
    p_hist, pd_hist, w_hist = [], [], []
    P_meas = Pd_meas = 0.0
    th_ref = 0.0
    Vprev = 0.0
    sf_on, sf_y0, sf_dir = False, 0.0, 0.0
    w_ref_prev = a_direct = 0.0
    log = []
    for k in range(int(Tend / T)):
        t = k * T
        # --- IMU（imu_ms 毎、MA で (ma−1)/2 × imu_ms 遅れ） ---
        new_imu = k % imu_ms == 0
        if new_imu:
            p_hist.append(hand(kind, t) + rng.normal(0, np.radians(0.05)))
            pd_hist.append((hand(kind, t + 1e-4) - hand(kind, t)) / 1e-4 + rng.normal(0, np.radians(0.3)))
            P_meas, Pd_meas = np.mean(p_hist[-ma:]), np.mean(pd_hist[-ma:])
            th_ref = -P_meas
        w_ref = -Pd_meas
        if direct:                    # gimbal.c の prof: 目標を IMU を通さず直接与える
            r, wd, ad = prof_one(int(kind[4:]), t)
            th_ref, w_ref, a_direct = np.radians(r), np.radians(wd), np.radians(ad)
            new_imu = True            # 1ms 毎に目標を更新（th_ref += w_ref·T をしない）
        y = np.floor(th / Q_ENC) * Q_ENC
        if ctrl[0] == "sf":
            K = ctrl[1]
            kf.update(y)
            if not new_imu:
                th_ref += w_ref * T
            v_lin = K[0] * (th_ref - kf.th) + K[1] * (w_ref - kf.w) + A * w_ref / B - kf.d
            if comp == "sat":
                vc = VF * np.clip(v_lin / 0.1, -1, 1)          # 線形部の符号（±0.1V で滑らかに）
            elif comp == "ref":
                vc = VF * np.sign(w_ref) if abs(w_ref) > 0.05 else VF * np.clip(v_lin / 0.1, -1, 1)
            else:
                vc = 0.0
            V = float(np.clip(v_lin + vc, -VLIM, VLIM))
            kf.set_input(V)
        elif ctrl[0] == "si":
            # 積分型サーボ: V = k1 e + k2 ė + a ω_ref/b + I − dr·d̂,  I += T (kI e + Kt (V_sat − V))
            (k1, k2, kI), dr = ctrl[1], ctrl[2]
            kf.update(y)
            if not new_imu:
                th_ref += w_ref * T
            e = th_ref - kf.th
            v_un = k1 * e + k2 * (w_ref - kf.w) + A * w_ref / B + I - dr * kf.d
            V = float(np.clip(v_un, -VLIM, VLIM))
            I += T * (kI * e + 1.0 * (V - v_un))
            kf.set_input(V)
        elif ctrl[0] == "sic":
            # 積分型サーボ＋摩擦補償（フィードフォワード）:
            #   動摩擦 fc·sat(ω_ref/WFC)、静止摩擦 張り付き中かつ遅れ側（e·ω_ref>0）で sf·sgn(ω_ref)、sn カウント進んだら切る
            (k1, k2, kI), fc, sf, sn = ctrl[1], ctrl[2], ctrl[3], ctrl[4]
            ka = ctrl[5] if len(ctrl) > 5 else 0.0            # 加速度フィードフォワード α_ref/b の係数
            wfc = ctrl[6] if len(ctrl) > 6 else WFC            # 補償を満額にする |ω_ref|
            kf.update(y)
            if not new_imu:
                th_ref += w_ref * T
            e = th_ref - kf.th
            sg = np.sign(w_ref) if abs(w_ref) >= wfc - 1e-9 else 0.0
            if sf_on and (sg != sf_dir or (y - sf_y0) * sf_dir >= sn * Q_ENC - 1e-9):
                sf_on = False
            if not sf_on and sf > 0 and kf.stick and sg != 0 and e * sg > 0:
                sf_on, sf_y0, sf_dir = True, y, sg
            vc = fc * np.clip(w_ref / wfc, -1, 1) + (sf * sf_dir if sf_on else 0.0)
            a_ref = a_direct if direct else (w_ref - w_ref_prev) / T   # prof はファームと同じく式から
            w_ref_prev = w_ref
            v_un = k1 * e + k2 * (w_ref - kf.w) + (A * w_ref + ka * a_ref) / B + I + vc
            V = float(np.clip(v_un, -VLIM, VLIM))
            I += T * (kI * e + 1.0 * (V - v_un))
            kf.set_input(V)
        else:
            _, kp, kd, ki = ctrl
            if k % 10 == 0:
                w_hist.append(y)
                Wma = np.mean(w_hist[-7:])
                Wd = np.mean([(w_hist[-1 - j] - w_hist[-6 - j]) / 0.05 for j in range(7)]) if len(w_hist) >= 12 else 0.0
                e = th_ref - Wma
                v = kp * e + kd * (w_ref - Wd) + I
                Vprev = float(np.clip(v, -VLIM, VLIM))
                I += TI * (ki * e + 1.0 * (Vprev - v))
            V = Vprev
        # --- 真のプラント（Karnopp 摩擦、静止 VS） ---
        for _ in range(nsub):
            if w == 0.0 and abs(V) <= VS:
                continue
            fr = VF * np.sign(w if w != 0.0 else V)
            wn = w + h * (-A * w + B * bs * (V - fr))
            w = 0.0 if (w != 0.0 and np.sign(wn) != np.sign(w)) else wn
            th += h * w
        log.append((t, -hand(kind, t + T), th, V))
    log = np.array(log)
    if return_log:
        return log
    e = np.degrees(log[:, 1] - log[:, 2])
    s = log[:, 0] > 0.5
    dV = np.abs(np.diff(log[:, 3]))
    return np.sqrt(np.mean(e[s] ** 2)), np.max(np.abs(e[s])), dV.mean(), np.mean(np.abs(log[s, 3]) >= VLIM - 1e-6)


def main():
    print("=== 1. 今の位置PD（10ms, kp4/kd0.2）の線形解析: 最大|z| と振動数 ===")
    for ki in [0, 2, 5]:
        cols = []
        for bs in [0.7, 1.0, 1.5]:
            r, wo = pd_radius(4, 0.2, ki, bs)
            cols.append(f"b×{bs}: |z|={r:.3f} ({wo:.0f}rad/s)")
        print(f"  ki={ki}: " + "   ".join(cols))
    for kp, kd in [(4, 0.0), (2, 0.0), (2, 0.2), (1, 0.0)]:
        r, wo = pd_radius(kp, kd, 0, 1.0)
        print(f"  kp={kp} kd={kd}: |z|={r:.3f} ({wo:.0f}rad/s)")

    print("\n=== 2・3. LQR（1ms）: K・閉ループ極・安定余裕（KF込み、b倍率・入力遅れ） ===")
    print(f"  KF L = {np.round(L3, 4)}")
    print(f"  {'θmax[°]':>7} {'ωmax':>5} {'Vmax':>5} | {'k1[V/rad]':>9} {'k2[V/(rad/s)]':>13} | {'閉ループ極[rad/s]':>24} | b倍率の範囲  遅れ許容")
    designs = []
    for th_deg in [0.5, 1.0, 2.0]:
        for w_max in [1.0, 3.0]:
            K, z = lqr(np.radians(th_deg), w_max, 1.0)
            p = poles_s(z)
            bmin, bmax, dmax = margins(K)
            designs.append((th_deg, w_max, K))
            ps = ", ".join(f"{x.real:.0f}{x.imag:+.0f}j" if abs(x.imag) > 0.5 else f"{x.real:.0f}" for x in p)
            print(f"  {th_deg:7.1f} {w_max:5.1f} {1.0:5.1f} | {K[0]:9.2f} {K[1]:13.3f} | {ps:>24} | "
                  f"{bmin:4.2f}〜{bmax:5.1f}   {dmax}ms")

    print("\n=== 4. 非線形シミュ: 誤差RMS / 最大 [°], |ΔV|平均[V/ms], 飽和率 ===")
    cases = [("今のPD kp4/kd0.2/ki2 (10ms)", ("pd", 4, 0.2, 2), "sat")]
    for th_deg, w_max, K in designs:
        if w_max == 3.0:
            cases.append((f"LQR θ{th_deg}° k=[{K[0]:.1f},{K[1]:.2f}] 補償sat", ("sf", K), "sat"))
    K1 = next(K for th_deg, w_max, K in designs if th_deg == 1.0 and w_max == 3.0)
    cases.append((f"LQR θ1.0° 補償ref(sgn ω_ref)", ("sf", K1), "ref"))
    cases.append((f"LQR θ1.0° 補償なし", ("sf", K1), "none"))
    kinds = ["sine0.5Hz±15°", "sine2Hz±5°", "ramp10°/s→hold", "slow2°/s"]
    print("  " + " " * 34 + "".join(f"{k:>24}" for k in kinds))
    for name, ctrl, comp in cases:
        row = []
        for kind in kinds:
            r, m, dv, sat = sim(ctrl, kind, comp=comp)
            row.append(f"{r:5.2f}/{m:5.1f} {dv:.3f} {sat:.2f}")
        print(f"  {name:34s}" + "".join(f"{c:>24}" for c in row))

    print("\n=== 4b. b の倍率を変えたとき（LQR θ1.0°, ramp→hold, 補償sat） ===")
    for bs in [0.6, 0.8, 1.0, 1.5, 2.0]:
        r, m, dv, sat = sim(("sf", K1), "ramp10°/s→hold", bs=bs)
        print(f"  b×{bs}: RMS {r:.2f}° 最大 {m:.1f}°  |ΔV| {dv:.3f}  飽和 {sat:.2f}")

    print("\n=== 5. IMU の周期と MA 点数（LQR θ1.0°, 補償 sgn(ω_ref)）: 誤差RMS/最大 [°] ===")
    print("  " + " " * 30 + "".join(f"{k:>18}" for k in kinds))
    for imu_ms, ma in [(10, 7), (5, 7), (2, 7), (2, 3), (1, 7), (1, 3), (2, 1), (1, 1)]:
        row = []
        for kind in kinds:
            r, m, dv, sat = sim(("sf", K1), kind, comp="ref", imu_ms=imu_ms, ma=ma)
            row.append(f"{r:5.2f}/{m:4.1f}")
        lag = (ma - 1) / 2 * imu_ms
        print(f"  IMU {imu_ms:2d}ms MA{ma} (遅れ{lag:4.1f}ms)     " + "".join(f"{c:>18}" for c in row))


def servo_gains(wn, zeta, alpha):
    """積分型サーボの極配置: s³ + (a + b k2) s² + b k1 s + b kI = (s+α)(s² + 2ζωn s + ωn²)"""
    c2, c1, c0 = 2 * zeta * wn + alpha, wn * wn + 2 * zeta * wn * alpha, alpha * wn * wn
    return np.array([c1 / B, (c2 - A) / B, c0 / B])


def servo_radius(K, bs=1.0, nd=0):
    """積分型サーボ（d̂ は制御に使わない）の閉ループ最大|z|。KF は公称モデル、真のプラント b×bs、入力遅れ nd 周期"""
    k1, k2, kI = K
    Ap, Bp = plant_d(T, bs)
    Am, Bm = plant_d(T)
    Ak = np.array([[Am[0, 0], Am[0, 1], Bm[0]], [0, Am[1, 1], Bm[1]], [0, 0, 1]])
    Bk = np.array([Bm[0], Bm[1], 0.0])
    n = 2 + 3 + 1 + nd + 1

    def step(s):
        x, xh, I, buf, Vp = s[:2], s[2:5], s[5], s[6:6 + nd], s[-1]
        xm = Ak @ xh + Bk * Vp
        xh_n = xm + L3 * (x[0] - xm[0])
        e = -xh_n[0]
        V = k1 * e - k2 * xh_n[1] + I
        out = np.zeros(n)
        out[:2] = Ap @ x + Bp * (buf[-1] if nd else V)
        out[2:5] = xh_n
        out[5] = I + T * kI * e
        if nd:
            out[6] = V
            out[7:6 + nd] = buf[:-1]
        out[-1] = V
        return out

    M = np.column_stack([step(np.eye(n)[i]) for i in range(n)])
    return np.max(np.abs(np.linalg.eigvals(M)))


def main_servo():
    """6. 積分型サーボ（d̂ を制御から外す）: 実機で d̂ が張り付き中に1カウント毎に約0.25V 跳ね、静止中に振動したため"""
    print("\n=== 6. 積分型サーボ（ζ=0.7, IMU 2ms）: 誤差RMS/最大 [°]、安定余裕 ===")
    kinds = ["sine0.5Hz±15°", "sine2Hz±5°", "ramp10°/s→hold", "slow2°/s"]
    for wn, al in [(20, 5), (20, 2), (20, 10), (15, 5), (30, 5)]:
        K = servo_gains(wn, 0.7, al)
        row = [sim(("si", K, 0.0), kind, imu_ms=2, ma=7)[:2] for kind in kinds]
        bmax = next((b for b in np.arange(1, 20, 0.1) if servo_radius(K, b) >= 1), np.inf)
        dmax = next((d for d in range(300) if servo_radius(K, 1, d) >= 1), np.inf)
        print(f"  ωn{wn} α{al} K=[{K[0]:.2f},{K[1]:.3f},{K[2]:.1f}]: "
              + "  ".join(f"{r:.2f}/{m:.1f}" for r, m in row) + f"  | b倍率〜{bmax:.1f} 遅れ許容{dmax}ms")


WFC = np.radians(2.0)   # 摩擦補償を満額にする |ω_ref| [rad/s]（ジャイロ静止ノイズ σ≈0.1°/s の20倍）


def main_fric():
    """7. 積分型サーボ＋摩擦補償（ω_ref で向きを決めるフィードフォワード）"""
    print("\n=== 7. 積分型サーボ ωn20 α5 kI=12 ＋摩擦補償（IMU 2ms）: 誤差RMS/最大 [°] ===")
    kinds = ["sine0.5Hz±15°", "sine2Hz±5°", "ramp10°/s→hold", "slow2°/s", "5°→hold"]
    K = servo_gains(20, 0.7, 5)
    K[2] = 12.0
    print("  " + " " * 26 + "".join(f"{k:>16}" for k in kinds) + "   |ΔV|")
    for fc, sf, sn in [(0, 0, 2), (0.15, 0, 2), (0.25, 0, 2), (0.30, 0, 2), (0.15, 0.15, 2), (0.25, 0.15, 2), (0.25, 0.30, 2)]:
        res = [sim(("sic", K, fc, sf, sn), kind, imu_ms=2, ma=7) for kind in kinds]
        print(f"  fc={fc:.2f} sf={sf:.2f} sn={sn}       " + "".join(f"{r[0]:7.2f}/{r[1]:5.1f}   " for r in res)
              + f"{np.mean([r[2] for r in res]):.4f}")
    print("  b×0.6 / b×1.6（fc=0.25 sf=0.15）:")
    for bs in [0.6, 1.6]:
        res = [sim(("sic", K, 0.25, 0.15, 2), kind, imu_ms=2, ma=7, bs=bs) for kind in kinds]
        print(f"  b×{bs}                     " + "".join(f"{r[0]:7.2f}/{r[1]:5.1f}   " for r in res))


if __name__ == "__main__":
    if "--fric" in sys.argv:
        main_fric()
    else:
        main()
        main_servo()
