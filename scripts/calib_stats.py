#!/usr/bin/env python3
"""Quantiles des mesures de calibrage : calib_stats.py <préfixe> [...]"""
import sys
def q(xs, p):
    xs = sorted(xs); i = min(len(xs) - 1, int(p * len(xs)))
    return xs[i]
for pre in sys.argv[1:]:
    d = {'com': [], 'plan': [], 'rtt': []}
    for suf in ('.recepteur', '.emetteur'):
        for line in open(pre + suf):
            k, v = line.split(); d[k].append(int(v))
    print(pre)
    for k, xs in d.items():
        if not xs: continue
        print(f"  {k:5} n={len(xs):5}  médiane={q(xs,.5):6} µs  q99={q(xs,.99):6} µs  "
              f"q999={q(xs,.999):6} µs  max={max(xs):6} µs")
