import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp

# ──── システムパラメータ ────
# 車体の半分（モーター1個が受け持つ分）。Mp, Rp, Ip は 2026-10-12 実測（pend_ident 転がり振動）
Mw = 0.026    # 車輪質量 [kg]（1個）
Mp = 0.2122   # 振子質量 [kg]（総質量476.3g − タイヤ52g の半分）
Rw = 0.028    # 車輪半径 [m]
Rp = 0.0561   # 車軸〜振子重心 [m]（釣り合い法 rp=50mm（タイヤ込み）から換算）
Ip = 0.000472 # 振子の重心まわり慣性モーメント [kg·m²]（半分）
Iw = 1.0192e-5 # 車輪慣性モーメント [kg·m²]
g  = 9.8

n    = 64.8    # ギヤ比
Im   = 2.813e-7 # モーター軸の慣性モーメント [Kg m^2]
kt   = 0.0018  # モーターのトルク定数 [Nm/A]
kb   = 0.0024  # モーターの逆機電力定数 [V sec/rad]
R    = 2.4     # モーター電気子の抵抗値 [Ω]
Voff = 0.30    # クーロン摩擦相当の電圧 ±0.30（wheel_ident 低速域）

# 複合慣性定数
alpha = (Mw + Mp) * Rw**2 + Mp * Rp**2 + Ip + Iw
beta  = Mp * Rw * Rp
gamma = (Mw + Mp) * Rw**2 + Iw

# ──── 制御ゲイン ────
# linearAnalysis.py の LQR（Q=diag[100,1,10,1], R=10）、Vin = Kp·θp + Kw·θw + Kd_p·θ̇p + Kd_w·θ̇w
Kp = 36.999
Kw = 0.3162
Kd_p = 4.8507
Kd_w = 0.6166
# ──── 状態方程式 ────
# 状態ベクトル: x = [θ_p, θ_w, θ̇_p, θ̇_w]
# 座標系: q = [θ_p, θ_w]（θ_w は振子ボディ基準の相対車輪角）
# 運動方程式: M(q)·q̈ + C(q,q̇)·q̇ + G(q) = τ
# tau_p = 0
# tau_w = - n**2 * Im * qddot[1] - n**2 * kt * kb / R * d_theta_w \
# - n * kt / R (V - v)
#
def deriv(t, x):
    theta_p, theta_w, d_theta_p, d_theta_w = x

    sinP = np.sin(theta_p)
    cosP = np.cos(theta_p)

    # 慣性行列 M
    M = np.array([
        [alpha + 2*beta*cosP, gamma + beta*cosP],
        [gamma + beta*cosP,   gamma + n**2 * Im]
    ])

    # コリオリ・遠心力ベクトル C(q,q̇)·q̇
    Cqdot = np.array([
        -beta * sinP * d_theta_p**2,
        -beta * sinP * d_theta_p**2
    ])

    # 重力ベクトル G
    G = np.array([-Mp * g * Rp * sinP, 0.0])

    # 摩擦力（粘性摩擦力のみ。実際はモーターの逆起電力による制動力）
    D = np.array([0.0, n**2 * kt * kb / R * d_theta_w])

    # 制御入力トルク τ
    Vin = Kp * theta_p + Kw * theta_w + Kd_p \
            * d_theta_p + Kd_w * d_theta_w
    V0 = Voff * np.tanh(Vin * 100)

    tau = np.array([0.0, n * kt / R *(Vin - V0)])

    # M·q̈ = τ - C·q̇ - G を解く
    qddot = np.linalg.solve(M, tau - Cqdot - G - D)

    return [d_theta_p, d_theta_w, qddot[0], qddot[1]]

# ──── 初期条件 ────
x0 = [0.02,  # θ_p  [rad]
      0.0,   # θ_w  [rad]
      0.1,   # θ̇_p [rad/s]
      0.0]   # θ̇_w [rad/s]

# ──── 数値積分（RK45）────
t_span = (0.0, 10.0)
t_eval = np.linspace(*t_span, 10000)

sol = solve_ivp(deriv, t_span, x0, t_eval=t_eval,
                method='RK45', rtol=1e-5, atol=1e-7)

# ──── 結果保存 ────
Vin_post = Kp * sol.y[0] + Kw * sol.y[1] + Kd_p * sol.y[2] + Kd_w * sol.y[3]
V0_post  = Voff * np.tanh(Vin_post * 100)
tau_ctrl_arr = n * kt / R * (Vin_post - V0_post)
header = 't,theta_p_deg,theta_w_rad,d_theta_p_degs,d_theta_w_rads,position_m,tau_ctrl_Nm'
data = np.column_stack([
    sol.t,
    np.degrees(sol.y[0]),
    sol.y[1],
    np.degrees(sol.y[2]),
    sol.y[3],
    sol.y[1] * Rw,
    tau_ctrl_arr,
])
np.savetxt('result.csv', data, delimiter=',', header=header, comments='')

# ──── プロット ────
theta_p_deg = np.degrees(sol.y[0])
position    = sol.y[1] * Rw      # 車輪位置 [m]
tau_ctrl    = tau_ctrl_arr        # 制御トルク [N·m]

fig, axes = plt.subplots(2, 2, figsize=(10, 7))
fig.suptitle('車輪型倒立振子シミュレーション', fontsize=13)

axes[0, 0].plot(sol.t, theta_p_deg)
axes[0, 0].axhline(0, color='k', lw=0.5)
axes[0, 0].set(ylabel='θ_p [deg]', title='振子角度', xlabel='時間 [s]')
axes[0, 0].grid(True)

axes[0, 1].plot(sol.t, position)
axes[0, 1].axhline(0, color='k', lw=0.5)
axes[0, 1].set(ylabel='位置 [m]', title='車輪位置', xlabel='時間 [s]')
axes[0, 1].grid(True)

axes[1, 0].plot(sol.t, np.degrees(sol.y[2]))
axes[1, 0].set(ylabel='θ̇_p [deg/s]', title='振子角速度', xlabel='時間 [s]')
axes[1, 0].grid(True)

axes[1, 1].plot(sol.t, tau_ctrl)
axes[1, 1].axhline(0, color='k', lw=0.5)
axes[1, 1].set(ylabel='τ [N·m]', title='制御トルク', xlabel='時間 [s]')
axes[1, 1].grid(True)

plt.tight_layout()
plt.show()
