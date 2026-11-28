"""Rebuild the vector chart from archived controller logs, without altering results."""
from pathlib import Path
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root = Path(__file__).resolve().parents[1]
folder = root / 'results' / 'engineering'
names = ['pd', 'pid', 'computed']
logs = [np.genfromtxt(folder / f'{name}.csv', delimiter=',', names=True) for name in names]
for d in logs[1:]:
    for key in ['time_s'] + [f'ref_rad_{j}' for j in range(1,7)]:
        if not np.array_equal(logs[0][key], d[key]):
            raise ValueError('Reference trajectories or time grids differ.')
values = []
for d in logs:
    err = np.column_stack([d[f'{a}_m']-d[f'target_{a}_m'] for a in 'xyz'])
    values.append(1000*np.sqrt(np.mean(np.sum(err**2, axis=1))))
fig, ax = plt.subplots(figsize=(8, 3.5), layout='constrained')
bars = ax.barh(['PD', 'PID', 'Computed torque'], values, color=['#637b91','#637b91','#007f87'], height=.52)
ax.invert_yaxis(); ax.set_xlim(0, .75)
ax.set_xlabel('Cartesian position RMSE (mm) — lower is better')
ax.set_title('Matched joint reference | 650 samples per controller', loc='left', fontsize=13, weight='bold')
for bar, val in zip(bars, values):
    ax.text(val+.012, bar.get_y()+bar.get_height()/2, f'{val:.4f}', va='center', fontsize=11)
ax.spines[['top','right','left']].set_visible(False); ax.tick_params(axis='y', length=0)
ax.xaxis.grid(True, alpha=.2); ax.set_axisbelow(True)
fig.savefig(root/'media'/'controller_comparison.svg', facecolor='white')
fig.savefig(root/'media'/'controller_comparison.png', dpi=300, facecolor='white')
