"""Figure for Block 4 (driving toward a whiteboard): smear and range error against true distance, per configuration.

    python fig_b4.py ../out/b4_board.csv <out.png>

Input: the per-frame CSV written by m30_board.py."""
import csv, sys, numpy as np
from collections import defaultdict
from style import *
setup()
R = list(csv.DictReader(open(sys.argv[1])))
grp = lambda c: 'D' if c.startswith('D_') else c
bins = np.arange(0.3, 4.75, 0.1)
fig, axs = plt.subplots(1, 2, figsize=(10.5, 3.8), sharex=True)
fig.subplots_adjust(wspace=0.28)
summary = []
for cfg in ('DEFAULT', 'NEAR', 'D'):
    rr = [r for r in R if grp(r['cfg']) == cfg and r['true'] not in ('', 'nan')]
    x = np.array([float(r['true']) for r in rr]); sm = np.array([float(r['smear']) for r in rr]); er = np.array([float(r['err']) for r in rr])
    xc, ms, me = [], [], []
    for lo in bins:
        k = (x >= lo) & (x < lo + 0.1)
        if k.sum() >= 5:
            xc.append(lo + 0.05); ms.append(np.median(sm[k])); me.append(np.median(er[k]))
    for ax, y in ((axs[0], ms), (axs[1], me)):
        ax.plot(xc, y, color=COL[cfg], lw=2, solid_capstyle='round')
    axs[0].plot([], [], color=COL[cfg], label=LABEL[cfg])
fig.legend(loc='upper left', ncol=3, bbox_to_anchor=(0.0, 1.06), fontsize=9)
axs[0].annotate('A: 69 mm smear at 0.6-0.8 m', (0.75, 69), xytext=(1.2, 62), fontsize=8.5, color=TXT, arrowprops=dict(arrowstyle='-', color='#9c9c9c', lw=0.8))
axs[1].annotate('A reads the board 9-10 cm too near', (0.68, -90), xytext=(1.1, -80), fontsize=8.5, color=TXT, arrowprops=dict(arrowstyle='-', color='#9c9c9c', lw=0.8))
axs[0].axhline(25, color='#9c9c9c', lw=0.8); axs[0].text(4.7, 26.5, '25 mm "clean" limit', ha='right', fontsize=8, color=TXT2)
axs[0].set_ylim(0, 75); axs[0].set_ylabel('smear, mm')
axs[0].set_title('Smear on a whiteboard while driving toward it')
axs[1].axhline(0, color='#9c9c9c', lw=0.8); axs[1].set_ylim(-100, 40)
axs[1].set_ylabel('range error, mm'); axs[1].set_title('Range error (negative = reads too near)')
for ax in axs:
    ax.set_xlabel('true distance M30 -> board, m'); ax.set_xlim(0.3, 5.2)
note(fig, 'Block 4, runs d2_b4_r1b_A, r6c_A, r7_A (A); r2_NEAR, r5_NEAR, r8_NEAR (NEAR); r3_D, r4_D, r9b_D (D, active setting FAR far / NEAR near, switch at ~2.6 m). '
          'Lines = median per 0.1 m distance bin over 3 approaches. True distance = wheel odometry scaled on each run\'s 1.5-4.5 m stretch. Below ~0.45 m every config exceeds 25 mm (minimum working range). The +/-15 mm ripple is common to all configs (robot motion / sensor), not a config effect.')
fig.savefig(sys.argv[2])
