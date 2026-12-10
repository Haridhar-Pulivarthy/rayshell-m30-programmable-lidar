"""Figure for the low-obstacle test: share of frames in which each object is detected, against distance.

    python fig_lowobj.py ../out/lowobj.csv <out.png> [min points, default 2]

Input: the per-frame CSV written by m30_lowobj.py. Also writes the plotted values as a CSV next to the results."""
import csv, sys, numpy as np
from style import *
setup()
MINPTS = int(sys.argv[3]) if len(sys.argv) > 3 else 2
ALIAS = {'A': 'DEFAULT', 'LOWFOCUS3': 'LOWFOCUS3', 'LOWFINE': 'LOWFINE', 'FAR': 'FAR'}
R = [dict(r, cfg=ALIAS[r['cfg']]) for r in csv.DictReader(open(sys.argv[1])) if r['run'] != 'd3_lo_r8_FAR']
objs = [('shoe', 'White shoe, 10 cm'), ('blackbox', 'Black box, 11 cm'), ('kleenex', 'Tissue box, 18 cm'), ('bottle', 'Bottle, 30 cm')]
cfgs = ['FAR', 'DEFAULT', 'LOWFOCUS3', 'LOWFINE']
edges = np.arange(1.0, 13.01, 1.0)
fig, axs = plt.subplots(1, 4, figsize=(12, 3.3), sharey=True)
rows = []
for ax, (o, title) in zip(axs, objs):
    for c in cfgs:
        rr = [r for r in R if r['cfg'] == c and r['obj'] == o]
        x = np.array([float(r['true']) for r in rr]); s = np.array([float(r['pts']) >= MINPTS for r in rr])
        xc, y = [], []
        for lo in edges[:-1]:
            k = (x >= lo) & (x < lo + 1)
            if k.sum() >= 5:
                xc.append(lo + 0.5); y.append(100 * s[k].mean()); rows.append(dict(object=o, config=c, bin_m=f'{lo:.0f}-{lo+1:.0f}', frames=int(k.sum()), detected_pct=round(100 * s[k].mean(), 1)))
        ax.plot(xc, y, color=COL[c], lw=2, label=LABEL[c] if o == 'shoe' else None)
    ax.axhline(80, color='#9c9c9c', lw=0.8)
    ax.set_title(title); ax.set_xlabel('distance to object, m'); ax.set_xlim(1, 13); ax.set_ylim(0, 103)
axs[0].set_ylabel('frames with the object detected, %'); axs[0].text(12.8, 82, '80 %', ha='right', fontsize=8, color=TXT2)
fig.legend(loc='upper left', ncol=4, bbox_to_anchor=(0.0, 1.08), fontsize=9)
note(fig, 'Low-obstacle drives (3 Dec): robot drives 12.4 m toward a row of objects. Pooled over 2 drives per config (FAR: 1 drive, d3_lo_r1_FAR; '
          'd3_lo_r8_FAR discarded). Detected = >= %d points on the object in a frame. Frame rates: A, FAR ~9.2 Hz; LOWFOCUS3 7.4 Hz; LOWFINE 3.0 Hz.' % MINPTS)
fig.savefig(sys.argv[2])
with open(sys.argv[2].replace('.png', '.csv').replace('01_Report/figures', '02_Results_Data'), 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
