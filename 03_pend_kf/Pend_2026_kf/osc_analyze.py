# 振動の周波数で V・P・Pd・enc・Wd の振幅と位相を求め、剛体の線形モデル（低速同定モーター）と比べる
# 使い方: python osc_analyze.py pend_20261012_230926 [...]
import sys, numpy as np
import os
D = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data') + '/'

# 線形モデル（stateEquation.py の機体＋wheel_ident の低速モーター ω̇=−1.8ω+73V を空転慣性で換算）
Mw, Mp, Rw, Rp, Ip, Iw, g = 0.026, 0.2122, 0.028, 0.0561, 0.000472, 1.0192e-5, 9.8
n, Im = 64.8, 2.813e-7
alpha = (Mw+Mp)*Rw**2 + Mp*Rp**2 + Ip + Iw
beta = Mp*Rw*Rp
gamma = (Mw+Mp)*Rw**2 + Iw
Jf = gamma + n**2*Im
bV, cw = 73*Jf, 1.8*Jf
M = np.array([[alpha+2*beta, gamma+beta], [gamma+beta, gamma+n**2*Im]])
def plant(f):
    s = 2j*np.pi*f
    # M q̈ = [Mp g Rp θp, bV V − cw θ̇w]
    A = M*s**2 - np.array([[Mp*g*Rp, 0], [0, -cw*s]])
    q = np.linalg.solve(A, np.array([0, bV]))
    return q  # θp/V, θw/V [rad/V]

def lockin(t, x, f):
    x = x - np.polyval(np.polyfit(t, x, 1), t)
    z = 2*np.mean(x*np.exp(-2j*np.pi*f*t))
    return z

if __name__ == '__main__':
    runs = sys.argv[1:]
    for r in runs:
        hdr = open(D+r+'.csv').readline()
        d = np.genfromtxt(D+r+'.csv', delimiter=',', skip_header=1, names=True)
        d = d[d['run'] == 1]
        t = d['t_ms']/1000
        # 後半の倒れる直前0.3sを除く
        m = t < t[-1]-0.3
        t = t[m]; d = d[m]
        V = d['V']
        dt = np.median(np.diff(t))
        F = np.fft.rfftfreq(len(V), dt); S = np.abs(np.fft.rfft(V-V.mean()))
        k = (F > 3) & (F < 20)
        f = F[k][np.argmax(S[k])]
        # 周波数を細かく合わせる
        fs = np.linspace(f-0.3, f+0.3, 121)
        f = fs[np.argmax([abs(lockin(t, V, x)) for x in fs])]
        zV = lockin(t, V, f)
        sat = np.mean(np.abs(V) > 4.55)*100
        print(f'\n{r}  {hdr.strip()}  {t[-1]-t[0]:.1f}s  f={f:.2f}Hz  V飽和{sat:.0f}%')
        print(f'  V  amp {abs(zV):6.2f} V')
        ph = lambda z: np.degrees(np.angle(z/zV))
        for c, u in [('P', 'deg'), ('Pd', 'deg/s'), ('enc', 'deg'), ('Wd', 'deg/s')]:
            z = lockin(t, d[c], f)
            print(f'  {c:3s} amp {abs(z):7.2f} {u:5s}  phase vs V {ph(z):+7.1f}°   ratio {abs(z)/abs(zV):7.2f} {u}/V')
        qp, qw = plant(f)
        print(f'  model(フィルタなし): θp/V {np.degrees(abs(qp)):.2f} deg/V {np.degrees(np.angle(qp)):+.0f}°'
              f' / θ̇p/V {np.degrees(abs(qp))*2*np.pi*f:.1f} deg/s/V {np.degrees(np.angle(1j*qp)):+.0f}°'
              f' / θw/V {np.degrees(abs(qw)):.2f} deg/V {np.degrees(np.angle(qw)):+.0f}°')
        # 測定 θp は P から（P はMA 70ms）、Pd の MA は設定値。enc は生
        zP = lockin(t, d['enc'], f)
        zPd = lockin(t, d['Pd'], f)
        print(f'  実測/モデル: enc {abs(zP)/abs(zV)/np.degrees(abs(qw)):.2f}倍・位相差 {ph(zP)-np.degrees(np.angle(qw)):+.0f}°'
              f' / Pd(フィルタ込み) {abs(zPd)/abs(zV)/(np.degrees(abs(qp))*2*np.pi*f):.2f}倍・位相差 {ph(zPd)-np.degrees(np.angle(1j*qp)):+.0f}°')
