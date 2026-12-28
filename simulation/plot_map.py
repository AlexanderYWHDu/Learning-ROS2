"""Plot three recorded /map snapshots in one coordinate system."""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch
import numpy as np

folder = Path(__file__).resolve().parents[1] / 'local_data' / 'maps'
frames = np.load(folder / 'lap.npz')
font_names = {f.name for f in font_manager.fontManager.ttflist}
font = next((f for f in ('Microsoft YaHei', 'Noto Sans CJK SC', 'SimHei') if f in font_names), None)
if font:
    plt.rcParams['font.sans-serif'] = [font]
ink, free, unknown = '#172c40', '#ffffff', '#b9c7d2'
fig, axes = plt.subplots(1, 3, figsize=(11.7, 4.2), facecolor='#f3f6f8')
fig.subplots_adjust(left=.025, right=.975, bottom=.045, top=.755, wspace=.055)
fig.text(.03, .88, '绕桌一圈，雷达看到了什么？' if font else 'Mapping a lap around the table',
         color=ink, size=17, weight='bold')
labels = ['已知空地', '障碍物', '未知'] if font else ['Free', 'Occupied', 'Unknown']
keys = [Patch(facecolor=c, label=l, edgecolor=unknown if c == free else c)
        for c, l in zip((free, ink, unknown), labels)]
fig.legend(handles=keys, loc='upper right', bbox_to_anchor=(.977,.976), frameon=False, ncol=3)
for ax, percent in zip(axes, (5, 50, 100)):
    data = frames[f'grid{percent}']
    x, y, res = frames[f'origin{percent}']
    h, w = data.shape
    ax.set_facecolor(unknown)
    ax.imshow(np.sign(data), origin='lower', interpolation='nearest',
              extent=(x, x+w*res, y, y+h*res), cmap=ListedColormap([unknown, free, ink]),
              vmin=-1, vmax=1)
    ax.set(xlim=(-1.92,1.92), ylim=(-.81,2.21), xticks=[], yticks=[])
    ax.spines[:].set_visible(False)
    title = f'行程 {percent}%' if font else f'{percent}% of lap'
    ax.set_title(title, loc='left', fontsize=12, color=ink, weight='bold', pad=8)
    area = (data == 0).sum() * res**2
    ax.set_title(('空地 ' if font else 'Free ') + f'{area:.2f} m²', loc='right', fontsize=11,
                 color='#00675e', pad=8)
fig.savefig(folder / 'lap.png', dpi=150)
