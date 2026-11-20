#!/usr/bin/env python3
"""Moniteur hors ligne du mode réel : reconstruit l'état normatif de référence.

    real_monitor.py <dossier> [<dossier> ...]   → une ligne CSV par dossier

Chaque processus a journalisé ses événements, horodatés sur l'horloge
monotone commune de la machine (µs depuis le début de l'expérience) :
    create id k auteur échéance     ouverture : naissance d'une obligation
    accept id entrant               émission d'une acceptation (effet normatif)
    undo id agent                   fermeture : acquittement
    trunc id agent                  retrait de l'action d'acquittement
    skip id agent                   agent non coopératif qui n'acquitte pas
    reg id débiteur                 (registre) nouveau débiteur publié
    stats …                         compteurs du processus à l'horizon
Les événements sont rejoués dans l'ordre des instants ; le débiteur ne change
qu'aux acceptations, et une acceptation sur une obligation déjà acquittée est
sans effet (définition du transfert).
"""
import glob, os, sys

FIELDS = ['dir', 'seed', 'regime', 'robots', 'modules', 'scale', 'tasks_done', 'tasks_left', 'opens',
          'closes', 'obligations', 'transfers', 'truncations', 'redundant', 'ruptures',
          'imputed_ok', 'illegit', 'v1_violations', 'a1_fail', 'end_s']


def analyse(d):
    params = dict(l.split(None, 1) for l in open(os.path.join(d, 'params.txt')).read().splitlines() if l)
    ev, reg, stats, horizons = [], [], [], []
    for f in glob.glob(os.path.join(d, '*.log')):
        for line in open(f):
            p = line.split()
            if len(p) < 2:
                continue
            t, kind = int(p[0]), p[1]
            if kind == 'reg':
                reg.append((t, int(p[2]), p[3]))
            elif kind == 'stats':
                stats.append(p[2:]); horizons.append(t)
            else:
                ev.append((t, kind, p[2:]))
    order = {'create': 0, 'accept': 1, 'undo': 2, 'trunc': 3, 'skip': 3}
    ev.sort(key=lambda e: (e[0], order[e[1]]))

    obs = {}            # id → dict(deb, d, pending, debtors)
    transfers = redundant = illegit = trunc = 0
    for t, kind, a in ev:
        if kind == 'create':
            oid, k, who, dl = int(a[0]), int(a[1]), a[2], int(a[3])
            obs[oid] = {'deb': who, 'd': dl, 'pending': True, 'hist': [(t, who)]}
        elif kind == 'accept':
            o = obs.get(int(a[0]))
            if o and o['pending']:
                o['deb'] = a[1]; o['hist'].append((t, a[1])); transfers += 1
        elif kind == 'undo':
            o = obs.get(int(a[0]))
            if o and o['pending']:
                if a[1] != o['deb']:
                    redundant += 1
                o['pending'] = False; o['t_acq'] = t
        elif kind == 'trunc':
            trunc += 1
            o = obs.get(int(a[0]))
            if o and o['pending'] and o['deb'] == a[1]:
                illegit += 1           # retrait alors que l'agent est encore débiteur
    # V1 : un débiteur unique à tout instant — vrai par construction de la
    # reconstruction ; on vérifie qu'aucune acceptation ne vise une obligation inconnue.
    v1 = sum(1 for t, kind, a in ev if kind == 'accept' and int(a[0]) not in obs)
    reg.sort()
    ruptures = imputed = 0
    horizon = min(horizons)            # fin de l'expérience : échéances postérieures non contrôlées
    for oid, o in obs.items():
        if o['d'] > horizon:
            continue
        acquitted_in_time = (not o['pending'] and o['t_acq'] <= o['d'])
        if acquitted_in_time:
            continue
        ruptures += 1
        deb_at_d = [w for (t, w) in o['hist'] if t <= o['d']][-1]
        pub = [w for (t, i, w) in reg if i == oid and t <= o['d']]
        if pub and pub[-1] == deb_at_d:
            imputed += 1
    s = [list(map(float, x)) for x in stats]
    tot = lambda i: sum(x[i] for x in s)
    end = max([e[0] for e in ev] + [0]) / 1e6
    return {'dir': os.path.basename(d.rstrip('/')), 'seed': params['seed'], 'regime': params['regime'],
            'robots': params['robots'], 'modules': params['modules'], 'scale': params['scale'],
            'tasks_done': int(tot(2)), 'tasks_left': int(tot(7)), 'opens': int(tot(0)),
            'closes': int(tot(1)), 'obligations': len(obs), 'transfers': transfers,
            'truncations': trunc, 'redundant': redundant, 'ruptures': ruptures,
            'imputed_ok': imputed, 'illegit': illegit, 'v1_violations': v1,
            'a1_fail': int(tot(4)), 'end_s': round(end, 1)}


if __name__ == '__main__':
    print(','.join(FIELDS))
    for d in sys.argv[1:]:
        r = analyse(d)
        print(','.join(str(r[f]) for f in FIELDS))
