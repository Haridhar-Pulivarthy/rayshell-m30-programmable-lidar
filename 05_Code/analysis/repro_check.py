"""Numeric comparison: 6 Dec re-run (complete local bags) vs the session-time outputs in handoff_1203/runs/viz_1202."""
import csv, sys, numpy as np
OLD = '../handoff_1203/runs/viz_1202/'
def cmpcsv(new, old, key):
    a = list(csv.DictReader(open(new))); b = list(csv.DictReader(open(old)))
    num = [c for c in a[0] if c not in key]
    md = 0.0; nd = 0
    for ra, rb in zip(a, b):
        if any(ra[k] != rb[k] for k in key): return f'rows differ in key columns (n={len(a)} vs {len(b)})'
        for c in num:
            try:
                x, y = float(ra[c]), float(rb[c])
            except ValueError:
                if ra[c] != rb[c]: nd += 1
                continue
            if np.isnan(x) and np.isnan(y): continue
            md = max(md, abs(x - y) / max(1e-9, abs(y)) if abs(y) > 1e-6 else abs(x - y))
    return f'{len(a)} vs {len(b)} rows; max relative difference {md:.2e}; non-numeric mismatches {nd}'
print('b4_board.csv  ', cmpcsv('out/b4_board.csv', OLD + 'b4_board.csv', ['run', 'cfg']))
print('b5_person.csv ', cmpcsv('out/b5_person.csv', OLD + 'b5_person.csv', ['run', 'stand', 'config']))
print('lowobj.csv    ', cmpcsv('out/lowobj.csv', OLD + 'lowobj.csv', ['run', 'cfg', 'obj']))
print('dark_targets  ', cmpcsv('runs/viz_1202/dark_targets.csv', OLD + 'dark_targets.csv', ['run', 'config', 'scan_board']))
