# Pend_2026_kf Step 2 のグラフ: 基準（真値の代わり）・今の処理（MA70）・KF を重ね、基準との差を並べる
#   基準（遅れなし・前後対称）: θp = Pdr の積分（0.05Hz 以下のドリフトは P の低域に置き換え）, θw = enc,
#                               θ̇p = Pdr のノッチ＋8Hz, θ̇w = enc の微分＋8Hz
#   図1: 4 状態 × [値, 基準との差]（区間 --t0 から --win 秒）  図2: 全体の d̂ と V
# 使い方: python kf_plot.py data/pend_xxx.csv [--t0 秒] [--win 秒] [--save]（--save は PNG だけ保存して表示しない）
import sys
import os
import argparse
import numpy as np
from scipy import signal
import matplotlib
import pend_kf as pk
import kf_compare as kc

REF, NOW, KF = '#52514e', '#eb6834', '#2a78d6'
INK2, GRID = '#52514e', '#e4e3df'
ROWS = [('P', 'P 傾き [deg]', 0), ('Pd', 'Pd 傾きの角速度 [deg/s]', 2),
        ('W', 'W 車輪の角度 [deg]', 1), ('Wd', 'Wd 車輪の角速度 [deg/s]', 3)]


def refs(lg):
    fs = 100
    t = lg['t']
    bn, an = pk.notch(fs)
    bl, al = signal.butter(2, 8, fs=fs)
    bh, ah = signal.butter(1, 0.05, 'high', fs=fs)
    ig = np.concatenate([[0], np.cumsum(0.5 * (lg['Pdr'][1:] + lg['Pdr'][:-1]) * np.diff(t))])
    p = signal.filtfilt(bh, ah, ig) + (lg['now'][:, 0] - signal.filtfilt(bh, ah, lg['now'][:, 0]))
    pd = signal.filtfilt(bl, al, signal.filtfilt(bn, an, lg['Pdr']))
    wd = signal.filtfilt(bl, al, np.gradient(lg['enc'], t))
    return np.c_[p, lg['enc'], pd, wd]


def style(ax):
    ax.grid(True, color=GRID, linewidth=0.8)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=9)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--t0', type=float, default=None)
    ap.add_argument('--win', type=float, default=4.0)
    ap.add_argument('--save', action='store_true')
    a = ap.parse_args()
    if a.save:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    plt.rcParams['font.family'] = 'MS Gothic'
    plt.rcParams['axes.unicode_minus'] = False

    lg = kc.load(a.csv)
    t = lg['t'] - lg['t'][0]
    r = refs(lg)
    n = len(t)
    sl = slice(50, n - 100) if n > 300 else slice(0, n)
    t0 = a.t0 if a.t0 is not None else max(0.0, t[n // 2] - a.win / 2)
    w = (t >= t0) & (t <= t0 + a.win)
    name = os.path.splitext(os.path.basename(a.csv))[0]

    fig, axs = plt.subplots(4, 2, figsize=(14, 11), sharex=True, gridspec_kw=dict(width_ratios=[1.4, 1]))
    fig.suptitle(f'{name}  推定の比較（{t0:.1f}〜{t0 + a.win:.1f}s）  灰 = 基準（真値の代わり）  橙 = 今の処理（MA70）  青 = KF',
                 fontsize=12)
    for row, (key, label, i) in enumerate(ROWS):
        x0, x1, rr = lg['now'][:, i], lg['kf'][:, i], r[:, i]
        e0, e1 = x0 - rr, x1 - rr
        rms0, rms1 = np.sqrt(np.mean(e0[sl]**2)), np.sqrt(np.mean(e1[sl]**2))
        l0, l1 = pk.lag_ms(x0[sl], rr[sl]), pk.lag_ms(x1[sl], rr[sl])
        ax = axs[row, 0]
        if key == 'W':
            ax.step(t[w], rr[w], where='post', color=REF, linewidth=2.5, label='基準（エンコーダ）')
        else:
            ax.plot(t[w], rr[w], color=REF, linewidth=2.5, label='基準')
        ax.plot(t[w], x0[w], color=NOW, linewidth=1.6, label=f'今 遅れ {l0:.0f}ms')
        ax.plot(t[w], x1[w], color=KF, linewidth=1.6, label=f'KF 遅れ {l1:.0f}ms')
        ax.set_ylabel(label, fontsize=10)
        ax.legend(loc='lower left', bbox_to_anchor=(0, 1.0), fontsize=9, frameon=False, ncol=3, borderaxespad=0.1)
        style(ax)
        ax = axs[row, 1]
        ax.axhline(0, color=INK2, linewidth=0.8)
        ax.plot(t[w], e0[w], color=NOW, linewidth=1.4, label=f'今 − 基準  RMS {rms0:.2f}')
        ax.plot(t[w], e1[w], color=KF, linewidth=1.4, label=f'KF − 基準  RMS {rms1:.2f}')
        ax.set_ylabel('基準との差', fontsize=10)
        ax.legend(loc='lower left', bbox_to_anchor=(0, 1.0), fontsize=9, frameon=False, ncol=2, borderaxespad=0.1)
        style(ax)
    axs[-1, 0].set_xlabel('時間 [s]')
    axs[-1, 1].set_xlabel('時間 [s]')
    fig.text(0.01, 0.005, 'RMS・遅れは運転全体（始め 0.5s・終わり 1s を除く）。P の基準はジャイロの積分（ドリフトのみ P の低域で置換）。'
             'Pa（加速度の角度）は倒立中の加速で歪むので使わない', fontsize=8, color=INK2)
    fig.tight_layout(rect=(0, 0.02, 1, 0.97))
    out1 = os.path.join(os.path.dirname(a.csv), f'{name}_kf.png')
    fig.savefig(out1, dpi=110)

    fig2, ax2 = plt.subplots(2, 1, figsize=(14, 6), sharex=True)
    fig2.suptitle(f'{name}  全体: KF の外乱推定 dh と、かけた電圧 V', fontsize=12)
    ax2[0].axhline(0, color=INK2, linewidth=0.8)
    ax2[0].plot(t, lg['dh'], color=KF, linewidth=1.2)
    ax2[0].axvspan(t0, min(t0 + a.win, t[-1]), color=GRID, alpha=0.6, linewidth=0)
    ax2[0].set_ylabel('dh 推定外乱 [V]')
    ax2[0].text(0.01, 0.92, f"平均 {lg['dh'][sl].mean():+.2f}V  σ {lg['dh'][sl].std():.2f}V（灰の帯 = 図1 の区間）",
                transform=ax2[0].transAxes, fontsize=9, color=INK2, va='top')
    ax2[1].axhline(0, color=INK2, linewidth=0.8)
    ax2[1].plot(t, lg['V'], color=REF, linewidth=1.0)
    ax2[1].set_ylabel('V [V]')
    ax2[1].set_xlabel('時間 [s]')
    for ax in ax2:
        style(ax)
    fig2.tight_layout(rect=(0, 0, 1, 0.95))
    out2 = os.path.join(os.path.dirname(a.csv), f'{name}_dhat.png')
    fig2.savefig(out2, dpi=110)
    print(out1)
    print(out2)
    if not a.save:
        plt.show()


if __name__ == '__main__':
    main()
