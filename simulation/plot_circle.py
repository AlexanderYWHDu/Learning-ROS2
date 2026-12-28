"""Plot the two most recent circle runs. Requires matplotlib and numpy."""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
import numpy as np

from pursuit import reference

folder = Path(__file__).resolve().parents[1] / 'local_data' / 'tracking'
zh = next((f for f in ('Microsoft YaHei', 'Noto Sans CJK SC', 'SimHei')
           if f in {font.name for font in font_manager.fontManager.ttflist}), None)
if zh:
    plt.rcParams.update({'font.sans-serif': [zh], 'axes.unicode_minus': False})

fig, (track, err) = plt.subplots(1, 2, figsize=(11, 4.5), width_ratios=[1, 1.48])
fig.subplots_adjust(left=.07, right=.975, bottom=.17, top=.76, wspace=.29)
for ax in (track, err):
    ax.spines[['top', 'right']].set_visible(False)
    ax.spines[['left', 'bottom']].set_color('#a6b5c1')
    ax.grid(color='#e7ebf1', linewidth=.8)
    ax.set_axisbelow(True)
    ax.tick_params(colors='#445667', length=0, pad=6)
track.set_aspect('equal')
track.set(xlabel='x (m)', ylabel='y (m)')
err.set(xlabel='行程进度 (%)' if zh else 'Distance travelled (%)',
        ylabel='横向误差 (cm)' if zh else 'Cross-track error (cm)', xlim=(0, 100))
for name, label, color in [('fixed', '固定转角' if zh else 'Fixed steering', '#cc5429'),
                           ('circle', 'Pure Pursuit', '#007f79')]:
    data = np.loadtxt(folder / (name+'.csv'), delimiter=',', skiprows=1)
    xy = data[:,1:3]
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(xy,axis=0),axis=1))]
    track.plot(*xy.T, lw=2.6, color=color, label=label)
    err.plot(100*distance/distance[-1], 100*data[:,7], lw=2.3, color=color)
track.plot(*reference('circle').T, '--', lw=1.4, color='#253951',
           label='目标圆' if zh else 'Reference')
track.scatter([0], [0], s=40, c='#253951', zorder=5)
err.set_ylim(bottom=0)
fig.text(.052, .895, '半径 0.50 m 的圆形跟踪实验' if zh else 'Tracking a 0.50 m circle',
         fontsize=17, weight='bold', color='#142c42')
fig.legend(loc='upper right', bbox_to_anchor=(.986, .972), frameon=False, ncol=3, fontsize=11)
fig.savefig(folder / 'circle-comparison.png', dpi=155)
