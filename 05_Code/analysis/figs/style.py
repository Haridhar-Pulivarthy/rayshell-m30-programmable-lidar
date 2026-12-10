"""Shared figure style for the handoff report (dataviz method: thin marks, recessive axes, fixed colour per config)."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
COL = {'DEFAULT': '#7a7a7a', 'D': '#257de0', 'NEAR': '#f47230', 'D2': '#00b894', 'NEAR2': '#00b894',
       'FAR': '#6a4ce2', 'LOWFINE': '#008a17', 'LOWFOCUS3': '#ee7fac'}
LABEL = {'DEFAULT': 'A (default)', 'D': 'D (adaptive switching)', 'NEAR': 'NEAR (near-range)',
         'D2': 'D2 (adaptive, second near setting)', 'FAR': 'FAR (far-range)', 'LOWFINE': 'LOWFINE (low band, finest pixels)',
         'LOWFOCUS3': 'LOWFOCUS3 (3-band focus)'}
TXT, TXT2, GRID = '#191919', '#666666', '#e6e6e6'
def setup():
    plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 9.5, 'axes.edgecolor': '#bdbdbd',
        'axes.linewidth': 0.6, 'axes.labelcolor': TXT2, 'xtick.color': TXT2, 'ytick.color': TXT2,
        'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.6, 'axes.spines.top': False,
        'axes.spines.right': False, 'axes.titlesize': 10.5, 'axes.titleweight': 'bold', 'axes.titlecolor': TXT,
        'axes.titlelocation': 'left', 'legend.frameon': False, 'lines.linewidth': 2, 'figure.dpi': 110,
        'savefig.dpi': 160, 'savefig.bbox': 'tight'})
def note(fig, s):
    fig.text(0.0, -0.02, s, ha='left', va='top', fontsize=8, color=TXT2, wrap=True)
