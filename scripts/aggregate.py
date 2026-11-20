#!/usr/bin/env python3
"""Agrège les exécutions de casier_sim : moyenne et IC à 95 % par configuration.

    aggregate.py results/x1.csv [--by regime,guard,robots,modules,loss]

W (travail évité, en actions physiques par tâche terminée) est calculé par graine, relativement au régime strict de la
même graine et de la même configuration (mesures appariées).
"""
import csv, math, sys
from collections import defaultdict

T975 = {2: 12.71, 3: 4.30, 4: 3.18, 5: 2.78, 10: 2.26, 20: 2.09, 30: 2.05, 50: 2.01, 100: 1.98}
def tq(n):
    ks = sorted(k for k in T975 if k <= n)
    return T975[ks[-1]] if ks else float('nan')

def ci(xs):
    n = len(xs)
    m = sum(xs) / n
    if n < 2: return m, float('nan')
    sd = math.sqrt(sum((x - m) ** 2 for x in xs) / (n - 1))
    return m, tq(n) * sd / math.sqrt(n)

def main():
    path = sys.argv[1]
    by = ['regime', 'guard', 'modules', 'tiroirs', 'robots', 'think_s', 'delta_s', 'loss']
    if '--by' in sys.argv: by = sys.argv[sys.argv.index('--by') + 1].split(',')
    rows = list(csv.DictReader(open(path)))
    ctx = [k for k in ['modules', 'tiroirs', 'robots', 'think_s', 'delta_s', 'loss'] if k in rows[0]]
    strict = {}
    for r in rows:
        if r['regime'] == 'strict':
            done = float(r['tasks_done'])
            strict[(r['seed'],) + tuple(r[k] for k in ctx)] = (float(r['opens']) + float(r['closes'])) / done
    groups = defaultdict(list)
    for r in rows: groups[tuple(r[k] for k in by)].append(r)
    cols = [('W', None), ('ruptures', 'ruptures'), ('illegit', 'illegit'), ('redundant', 'redundant'),
            ('transfers', 'transfers'), ('D_s', 'degraded_s'), ('msg/obl', None), ('E', 'e_mean'),
            ('B', None), ('deadlock', 'deadlock')]
    print(','.join(by + ['n'] + [f'{c}_mean,{c}_ci95' for c, _ in cols]))
    for key in sorted(groups):
        g = groups[key]
        vals = defaultdict(list)
        for r in g:
            ref = strict.get((r['seed'],) + tuple(r[k] for k in ctx))
            act = (float(r['opens']) + float(r['closes'])) / float(r['tasks_done'])   # par tâche terminée
            if ref: vals['W'].append(1 - act / ref)
            ob = float(r['obligations'])
            vals['msg/obl'].append(float(r['msgs_sent']) / ob if ob else 0)
            ta = float(r['tasks_arrived'])
            vals['B'].append(float(r['tasks_done']) / ta if ta else 0)
            for c, f in cols:
                if f: vals[c].append(float(r[f]))
        out = list(key) + [str(len(g))]
        for c, _ in cols:
            if vals[c]:
                m, h = ci(vals[c]); out += [f'{m:.4g}', f'{h:.3g}']
            else:
                out += ['', '']
        print(','.join(out))

main()
