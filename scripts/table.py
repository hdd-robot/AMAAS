#!/usr/bin/env python3
"""Tableau lisible : table.py fichier.csv clé1,clé2,… [colonnes]"""
import subprocess, sys, csv, io
f, by = sys.argv[1], sys.argv[2]
cols = (sys.argv[3] if len(sys.argv) > 3 else 'W,ruptures,illegit,redundant,D_s,msg/obl,B').split(',')
out = subprocess.run([sys.executable, __file__.replace('table.py', 'aggregate.py'), f, '--by', by],
                     capture_output=True, text=True).stdout
rows = list(csv.reader(io.StringIO(out))); h = rows[0]; idx = {k: i for i, k in enumerate(h)}
keys = by.split(',')
def num(x):
    try: return float(x)
    except: return x
rows = sorted(rows[1:], key=lambda r: [num(r[idx[k]]) for k in keys])
print(' '.join(f'{k:>8}' for k in keys) + ''.join(f'{c:>16}' for c in cols))
for r in rows:
    line = ' '.join(f'{r[idx[k]]:>8}' for k in keys)
    for c in cols:
        m, h95 = r[idx[c + '_mean']], r[idx[c + '_ci95']]
        m = float(m); h95 = float(h95) if h95 not in ('', 'nan') else 0
        if c in ('W', 'B'): line += f'{100*m:9.1f}±{100*h95:5.1f}'
        else: line += f'{m:9.2f}±{h95:5.2f}' if m < 100 else f'{m:9.0f}±{h95:5.0f}'
    print(line)
