import numpy as np
import matplotlib.pyplot as plt
from scipy.integrate import solve_ivp
from scipy.linalg import solve_continuous_are

# ──── システムパラメータ（stateEquation.py と共通） ────
# 車体の半分。Mp, Rp, Ip は 2026-10-12 実測（pend_ident 転がり振動）、モーター定数は文献値
Mw = 0.026;    Mp = 0.2122;   Rw = 0.028;   Rp = 0.0561
Ip = 0.000472; Iw = 1.0192e-5; g = 9.8
n  = 64.8;     Im = 2.813e-7;  kt = 0.0018; kb = 0.0024
R  = 2.4;      Voff = 0.30

alpha = (Mw + Mp) * Rw**2 + Mp * Rp**2 + Ip + Iw
beta  = Mp * Rw * Rp
gamma = (Mw + Mp) * Rw**2 + Iw

# トラ技2019年7月号のゲイン
Kp = 29.0;  Kw = 0.09293;  Kd_p = 4.5;  Kd_w = 0.37

# ──── 線形化（平衡点 θ_p=0） ────
M0 = np.array([
    [alpha + 2*beta,  gamma + beta      ],
    [gamma + beta,    gamma + n**2 * Im ]
])
M0_inv = np.linalg.inv(M0)

D_c = n**2 * kt * kb / R   # 逆起電力ダンピング係数 [Nm/(rad/s)]
B_c = n * kt / R            # 電圧→トルク変換係数  [Nm/V]

A = np.zeros((4, 4))
A[0, 2] = 1.0
A[1, 3] = 1.0
A[2, 0] =  M0_inv[0, 0] * Mp * g * Rp
A[3, 0] =  M0_inv[1, 0] * Mp * g * Rp
A[2, 3] = -M0_inv[0, 1] * D_c
A[3, 3] = -M0_inv[1, 1] * D_c

B = np.zeros((4, 1))
B[2, 0] = M0_inv[0, 1] * B_c
B[3, 0] = M0_inv[1, 1] * B_c

# ──── LQR 設計 ────
# 状態の重み Q: [θ_p, θ_w, θ̇_p, θ̇_w]
# 入力の重み R: [Vin]
# R=1 だと最速極 −52rad/s で遅れ許容 10ms（10ms周期）しかない → R=10（最速極 −19、遅れ許容 40ms）
Q     = np.diag([100.0, 1.0, 10.0, 1.0])
R_lqr = np.array([[10.0]])

P         = solve_continuous_are(A, B, Q, R_lqr)
K_lqr_std = np.linalg.inv(R_lqr) @ B.T @ P   # 標準形: u = -K_lqr_std * x
K_lqr     = -K_lqr_std                         # 本系の表現: u = K_lqr * x
Kp_l, Kw_l, Kd_p_l, Kd_w_l = K_lqr[0]

# 閉ループ行列
K_cur     = np.array([[Kp, Kw, Kd_p, Kd_w]])
Acl_cur   = A + B @ K_cur
Acl_lqr   = A + B @ K_lqr

# ──── 結果表示 ────
print("A =")
print(np.array2string(A, precision=4, suppress_small=True))
print("\nB =")
print(np.array2string(B, precision=4, suppress_small=True))

print("\n┌─────────────────────────────────────────┐")
print("│         現在のゲイン      LQR ゲイン      │")
print(f"│  Kp   : {Kp:10.5f}   {Kp_l:12.5f}   │")
print(f"│  Kw   : {Kw:10.5f}   {Kw_l:12.5f}   │")
print(f"│  Kd_p : {Kd_p:10.5f}   {Kd_p_l:12.5f}   │")
print(f"│  Kd_w : {Kd_w:10.5f}   {Kd_w_l:12.5f}   │")
print("└─────────────────────────────────────────┘")
# Pend_2026 motor.c: volts = −(K[0]·P_angle + K[1]·P_angle_dot + K[2]·W_angle + K[3]·W_angle_dot)·deg2rad
#   volts>0 → CCW。本系の Vin = +K_lqr·x と比べて K_pend = −K_lqr（並び順も異なる）
print(f"\nPend_2026 用 K[4] = {{ {-Kp_l:.3f}f, {-Kd_p_l:.4f}f, {-Kw_l:.4f}f, {-Kd_w_l:.4f}f }}"
      "  (P_angle, P_angle_dot, W_angle, W_angle_dot)")

print("\n固有値（現在）:")
for ev in sorted(np.linalg.eigvals(Acl_cur), key=lambda e: e.real):
    print(f"  {ev:.4f}")
print("固有値（LQR）:")
for ev in sorted(np.linalg.eigvals(Acl_lqr), key=lambda e: e.real):
    print(f"  {ev:.4f}")

# ──── 非線形シミュレーション（ゲインを引数で切り替え） ────
def make_nl_deriv(Kp_, Kw_, Kd_p_, Kd_w_):
    def deriv(t, x):
        theta_p, theta_w, d_theta_p, d_theta_w = x
        sinP = np.sin(theta_p)
        cosP = np.cos(theta_p)
        M = np.array([
            [alpha + 2*beta*cosP, gamma + beta*cosP],
            [gamma + beta*cosP,   gamma + n**2 * Im]
        ])
        Cqdot = np.array([-beta*sinP*d_theta_p**2, -beta*sinP*d_theta_p**2])
        G     = np.array([-Mp*g*Rp*sinP, 0.0])
        D     = np.array([0.0, D_c * d_theta_w])
        Vin   = Kp_*theta_p + Kw_*theta_w + Kd_p_*d_theta_p + Kd_w_*d_theta_w
        V0    = Voff * np.tanh(Vin * 100)
        tau   = np.array([0.0, B_c * (Vin - V0)])
        qddot = np.linalg.solve(M, tau - Cqdot - G - D)
        return [d_theta_p, d_theta_w, qddot[0], qddot[1]]
    return deriv

def calc_vin(sol, Kp_, Kw_, Kd_p_, Kd_w_):
    return Kp_*sol.y[0] + Kw_*sol.y[1] + Kd_p_*sol.y[2] + Kd_w_*sol.y[3]

x0     = [0.02, 0.0, 0.1, 0.0]
t_span = (0.0, 10.0)
t_eval = np.linspace(*t_span, 10000)

sol_cur = solve_ivp(make_nl_deriv(Kp,   Kw,   Kd_p,   Kd_w),
                    t_span, x0, t_eval=t_eval, method='RK45', rtol=1e-5, atol=1e-7)
sol_lqr = solve_ivp(make_nl_deriv(Kp_l, Kw_l, Kd_p_l, Kd_w_l),
                    t_span, x0, t_eval=t_eval, method='RK45', rtol=1e-5, atol=1e-7)

# ──── プロット1: 線形 vs 非線形（現在のゲイン） ────
def deriv_linear_cur(t, x):
    return Acl_cur @ np.array(x)

sol_lin = solve_ivp(deriv_linear_cur, t_span, x0, t_eval=t_eval,
                    method='RK45', rtol=1e-5, atol=1e-7)

fig1, axes1 = plt.subplots(2, 2, figsize=(11, 7))
fig1.suptitle('Nonlinear vs Linear  (current gains, x0: θ_p=0.02 rad)', fontsize=12)
for ax, y_nl, y_lin, ylabel, title in zip(
    axes1.flat,
    [np.degrees(sol_cur.y[0]), sol_cur.y[1]*Rw,
     np.degrees(sol_cur.y[2]), sol_cur.y[3]],
    [np.degrees(sol_lin.y[0]), sol_lin.y[1]*Rw,
     np.degrees(sol_lin.y[2]), sol_lin.y[3]],
    ['θ_p [deg]', 'position [m]', 'dθ_p [deg/s]', 'dθ_w [rad/s]'],
    ['Pendulum angle', 'Wheel position', 'Pendulum ang. vel.', 'Wheel ang. vel.']
):
    ax.plot(sol_cur.t, y_nl,  color='tab:blue',   lw=1.5, label='Nonlinear')
    ax.plot(sol_lin.t, y_lin, color='tab:orange',  lw=1.5, ls='--', label='Linear')
    ax.axhline(0, color='k', lw=0.5)
    ax.set(ylabel=ylabel, title=title, xlabel='t [s]')
    ax.legend(fontsize=8)
    ax.grid(True)
plt.tight_layout()

# ──── プロット2: 現在のゲイン vs LQR ────
Vin_cur = calc_vin(sol_cur, Kp,   Kw,   Kd_p,   Kd_w)
Vin_lqr = calc_vin(sol_lqr, Kp_l, Kw_l, Kd_p_l, Kd_w_l)

fig2, axes2 = plt.subplots(2, 2, figsize=(11, 7))
fig2.suptitle(f'Toragi gains vs LQR  (Q=diag[100,1,10,1], R=10)', fontsize=12)

datasets = [
    (np.degrees(sol_cur.y[0]), np.degrees(sol_lqr.y[0]), 'θ_p [deg]',  'Pendulum angle'),
    (sol_cur.y[1]*Rw,          sol_lqr.y[1]*Rw,          'pos [m]',    'Wheel position'),
    (np.degrees(sol_cur.y[2]), np.degrees(sol_lqr.y[2]), 'dθ_p [deg/s]', 'Pendulum ang. vel.'),
    (Vin_cur,                   Vin_lqr,                   'Vin [V]',    'Control voltage'),
]
for ax, (y_cur, y_lqr, ylabel, title) in zip(axes2.flat, datasets):
    ax.plot(sol_cur.t, y_cur, color='tab:blue',  lw=1.5, label='Current')
    ax.plot(sol_lqr.t, y_lqr, color='tab:red',   lw=1.5, ls='--', label='LQR')
    ax.axhline(0, color='k', lw=0.5)
    ax.set(ylabel=ylabel, title=title, xlabel='t [s]')
    ax.legend(fontsize=8)
    ax.grid(True)
plt.tight_layout()

plt.show()
