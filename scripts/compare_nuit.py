#!/usr/bin/env python3
"""Compare les résultats de la nuit à ceux rapportés dans l'article (results/, results/calibre/)."""
import csv, glob, os
def load(p):
    return sorted(tuple(r) for r in csv.reader(open(p)))[:-1] if os.path.exists(p) else None
for new_dir, old_dir in [('results/nuit/pessimiste', 'results'), ('results/nuit/calibre', 'results/calibre')]:
    for f in sorted(glob.glob(new_dir + '/*.csv')):
        old = os.path.join(old_dir, os.path.basename(f))
        a, b = load(f), load(old)
        if b is None: print(f'{f}: pas de référence'); continue
        print(f'{f}: {"identique" if a == b else f"DIFFÉRENT ({len(set(a) ^ set(b))} lignes)"} ({len(a)} lignes)')
