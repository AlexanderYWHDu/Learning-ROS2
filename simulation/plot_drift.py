"""Plot the latest synchronized SLAM and odometry measurements."""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import numpy as np
from matplotlib import font_manager, pyplot as plt


def main():
    folder = Path(__file__).resolve().parents[1] / 'local_data' / 'drift'
    data = np.genfromtxt(folder / 'poses.csv', names=True, delimiter=',')
    names = {f.name for f in font_manager.fontManager.ttflist}
    font = next((f for f in ('Microsoft YaHei', 'Noto Sans CJK SC', 'SimHei') if f in names), None)
    if font:
        plt.rcParams.update({'font.sans-serif': [font], 'axes.unicode_minus': False})
    fig, (path, err) = plt.subplots(1, 2, figsize=(11.8, 4.75), width_ratios=[1, 1.3])
    fig.subplots_adjust(left=.072, right=.975, top=.765, bottom=.16, wspace=.27)
    ink = '#142d43'
    fig.text(.04, .89, '同一圈行程中的定位偏差' if font else 'Localization error over one lap',
             fontsize=17, weight='bold', color=ink)
    for ax in (path, err):
        ax.spines[['top', 'right']].set_visible(False)
        ax.spines[['bottom', 'left']].set_color('#a7b5c0')
        ax.grid(color='#e5ebef')
        ax.set_axisbelow(True)
        ax.tick_params(length=0, pad=5, colors='#405669')
    path.set_aspect('equal')
    path.set(xlabel='x (m)', ylabel='y (m)')
    err.set(xlabel='仿真时间 (s)' if font else 'Simulation time (s)',
            ylabel='位置误差 (cm)' if font else 'Position error (cm)')
    path.plot(data['truth_x'], data['truth_y'], c='#00935f', lw=3.6,
              label='仿真真值' if font else 'Ground truth')
    for key, label, color, style in [('odom', '漂移里程计' if font else 'Odometry', '#cf4139', '--'),
                                     ('slam', 'SLAM', '#2056c3', '-')]:
        path.plot(data[key+'_x'], data[key+'_y'], lw=1.9, color=color, label=label, ls=style)
        err.plot(data['t'], 100*data[key+'_m'], lw=2, color=color, ls=style)
    path.scatter(data['truth_x'][0], data['truth_y'][0], c=ink, s=32, zorder=5)
    err.set_xlim(left=0, right=data['t'][-1])
    err.set_ylim(bottom=0)
    fig.legend(loc='upper right', bbox_to_anchor=(.985,.962), frameon=False, ncol=3, fontsize=11)
    fig.savefig(folder / 'comparison.png', dpi=150)


if __name__ == '__main__':
    main()
