"""Plot saved particle positions and time-matched truth/estimate pairs."""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
import numpy as np
from PIL import Image
import yaml


def main():
    root = Path(__file__).resolve().parents[1] / 'local_data'
    folder = root / 'amcl'
    frames = np.load(folder / 'particles.npz')
    poses = np.loadtxt(folder / 'poses.csv', delimiter=',', skiprows=1)
    meta = yaml.safe_load((root / 'maps' / 'room.yaml').read_text())
    cells = np.asarray(Image.open(root / 'maps' / meta['image']))
    x, y, _ = meta['origin']
    h, w = cells.shape
    res = meta['resolution']
    names = {f.name for f in font_manager.fontManager.ttflist}
    font = next((f for f in ('Microsoft YaHei', 'Noto Sans CJK SC', 'SimHei') if f in names), None)
    if font:
        plt.rcParams.update({'font.sans-serif': [font], 'axes.unicode_minus': False})
    ink, unknown, orange, green, blue = '#173147', '#c8d4dd', '#d86a15', '#00855d', '#2056c7'
    fig, axes = plt.subplots(1, 3, figsize=(12, 4.7), facecolor='#f3f6f8')
    fig.subplots_adjust(left=.025, right=.975, bottom=.145, top=.765, wspace=.055)
    fig.text(.029, .888, 'AMCL 如何找回小车的位置' if font else 'Global localization with AMCL',
             color=ink, fontsize=17, weight='bold')
    labels = ['粒子', '仿真真值', 'AMCL 估计'] if font else ['Particles', 'Truth', 'AMCL estimate']
    legend = [Line2D([], [], color=c, label=l, ls='', marker=m, ms=8)
              for c, m, l in zip((orange, green, blue), ('.', 'o', 'x'), labels)]
    fig.legend(handles=legend, loc='upper right', bbox_to_anchor=(.979,.969),
               ncol=3, fontsize=11, frameon=False, handletextpad=.15)
    times = frames['times']
    for ax, i in zip(axes, [0, np.argmin(abs(times-2.5)), len(times)-1]):
        p = frames[f'p{i}']
        sample = poses[np.argmin(abs(poses[:, 0]-times[i]))]
        ax.set_facecolor(unknown)
        ax.imshow(np.where(cells < 50, 0, np.where(cells < 240, 1, 2)), vmin=0, vmax=2,
                  cmap=ListedColormap([ink, unknown, 'white']), interpolation='nearest',
                  extent=(x, x+w*res, y, y+h*res))
        ax.scatter(p[:, 0], p[:, 1], s=5, alpha=.42, marker='.', c=orange, linewidths=0)
        ax.scatter(*sample[1:3], facecolors='none', edgecolors=green, s=123, linewidths=2.3)
        ax.scatter(*sample[4:6], marker='x', c=blue, s=65, linewidths=2.5)
        ax.set(xlim=(-1.82, 1.82), ylim=(-.73, 2.13), xticks=[], yticks=[])
        ax.spines[:].set_visible(False)
        stamp = ('起步前' if font else 'Before motion') if i == 0 else f'{times[i]:.1f} s'
        ax.set_title(stamp, loc='left', fontsize=12, weight='bold', color=ink, pad=9)
        ax.set_title(f'{len(p):,}' + (' 个粒子' if font else ' particles'), loc='right',
                     fontsize=11, color=ink, pad=9)
        ax.set_xlabel(('位置误差  ' if font else 'Position error   ') + f'{sample[7]*100:.1f} cm',
                      labelpad=10, color=ink, fontsize=12)
    fig.savefig(folder / 'convergence.png', dpi=145)


if __name__ == '__main__':
    main()
