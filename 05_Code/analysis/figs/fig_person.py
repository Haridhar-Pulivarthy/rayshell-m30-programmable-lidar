"""Figure for the Block 5 person test (fig_block5_person.png).

    python fig_person.py

Input: ../out/b5_person.csv (m30_person.py). The output folder is the variable D at the top of the script."""
import csv, sys, numpy as np
from style import *
setup()
D = '../../deliverable/01_Report/figures/'
# ---- Block 5 person
R = [r for r in csv.DictReader(open('../out/b5_person.csv')) if r['run'] != 'd2_b5_r2']
order = [('near', 'DEFAULT'), ('near', 'NEAR'), ('near', 'D_NEAR'), ('near', 'D_NEAR2'), ('far', 'DEFAULT'), ('far', 'NEAR'), ('far', 'D_FAR')]
cmap = {'D_NEAR': 'D', 'D_FAR': 'D', 'D_NEAR2': 'D2'}
nm = {'DEFAULT': 'A (default)', 'NEAR': 'NEAR', 'D_NEAR': 'D, near setting', 'D_FAR': 'D, far setting', 'D_NEAR2': 'D2, near setting'}
fig, axs = plt.subplots(1, 3, figsize=(12, 3.4)); fig.subplots_adjust(wspace=0.12)
rng = np.random.default_rng(1)
for ax, (stand, col, ttl, xl) in zip(axs, [('near', 'person_m', 'Person at 0.5 m: measured range', 'measured range, m'),
                                          ('near', 'pix_sd_mm', 'Person at 0.5 m: pixel jitter', 'jitter on the person, mm'),
                                          ('far', 'pix_sd_mm', 'Person at 4 m: pixel jitter', 'jitter on the person, mm')]):
    cf = [c for s, c in order if s == stand]
    for i, c in enumerate(cf):
        v = np.array([float(r[col]) for r in R if r['stand'] == stand and r['config'] == c])
        ax.scatter(v, i + rng.uniform(-0.12, 0.12, len(v)), s=22, color=COL[cmap.get(c, c)], alpha=0.85, zorder=3)
        ax.plot([np.median(v)] * 2, [i - 0.3, i + 0.3], color=TXT, lw=1.5)
    ax.set_yticks(range(len(cf))); ax.set_yticklabels([nm[c] for c in cf] if ax is not axs[1] else []); ax.invert_yaxis()
    ax.set_title(ttl); ax.set_xlabel(xl)
axs[0].axvline(0.5, color='#9c9c9c', lw=0.8, ls='--'); axs[0].text(0.497, -0.35, 'tape 0.5 m', ha='right', fontsize=8, color=TXT2)
note(fig, 'Block 5 (2 Dec): robot parked, a person walks in to 0.5 m and back out to 4 m. Runs d2_b5_r3 ... d2_b5_r11 (9 recordings, 2 walks each); '
          'dots = one 5 s stand, bar = median. Jitter includes body sway. Data: 02_Results_Data/block5_person_stands.csv.')
fig.savefig(D + 'fig_block5_person.png'); plt.close(fig)
