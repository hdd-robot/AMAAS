#!/usr/bin/env python3
"""Compare les résultats de la nuit à ceux rapportés dans l'article (results/, results/calibre/).

La comparaison porte sur les colonnes communes aux deux fichiers (les anciens
fichiers peuvent en avoir moins) ; une différence est attribuée aux colonnes
dont le retrait rend les deux fichiers identiques.
"""
import csv, glob, os, sys
base = sys.argv[1] if len(sys.argv) > 1 else 'results/nuit'
for new_dir, old_dir in [(base + '/pessimiste', 'results'), (base + '/calibre', 'results/calibre')]:
    for f in sorted(glob.glob(new_dir + '/*.csv')):
        old = os.path.join(old_dir, os.path.basename(f))
        if not os.path.exists(old):
            print(f'{f}: pas de référence'); continue
        A, B = list(csv.DictReader(open(f))), list(csv.DictReader(open(old)))
        cols = [c for c in A[0] if c in B[0]]
        key = lambda rows, cs: sorted(tuple(r[c] for c in cs) for r in rows)
        if key(A, cols) == key(B, cols):
            print(f'{f}: identique ({len(A)} lignes, {len(cols)} colonnes communes)'); continue
        culprits = [c for c in cols if key(A, [x for x in cols if x != c]) == key(B, [x for x in cols if x != c])]
        print(f'{f}: DIFFÉRENT' + (f' (seulement par {culprits})' if culprits else ''))
