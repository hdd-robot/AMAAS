#!/usr/bin/env python3
"""Données des figures de l'article (scénario pessimiste) : figdata.py <dossier résultats> <dossier sortie>"""
import csv, io, subprocess, sys, os
res, out = sys.argv[1], sys.argv[2]
agg = os.path.join(os.path.dirname(__file__), 'aggregate.py')
def table(f, by):
    txt = subprocess.run([sys.executable, agg, os.path.join(res, f), '--by', by], capture_output=True, text=True).stdout
    return list(csv.DictReader(io.StringIO(txt)))
def write(name, rows, keyf, regimes, cols, scale):
    with open(os.path.join(out, name), 'w') as fh:
        fh.write('x ' + ' '.join(f'{r}_{c} {r}_{c}_ci' for r in regimes for c in cols) + '\n')
        xs = sorted({keyf(r) for r in rows})
        for x in xs:
            line = [f'{x:g}']
            for rg in regimes:
                row = [r for r in rows if keyf(r) == x and r['regime'] == rg][0]
                for c in cols:
                    m, h = float(row[c + '_mean']), row[c + '_ci95']
                    h = float(h) if h not in ('', 'nan') else 0.0
                    line += [f'{scale[c]*m:.4g}', f'{scale[c]*h:.3g}']
            fh.write(' '.join(line) + '\n')
x1 = table('x1a_charge.csv', 'robots,regime')
write('x1_charge.dat', x1, lambda r: round(int(r['robots']) / 15, 3),
      ['need', 'avis', 'spec', 'global'], ['W', 'ruptures'], {'W': 100, 'ruptures': 1})
x2 = table('x2_pertes.csv', 'loss,regime')
write('x2_pertes.dat', x2, lambda r: 100 * float(r['loss']),
      ['need', 'avis'], ['W', 'redundant'], {'W': 100, 'redundant': 1})
print('ok')
