#!/usr/bin/env python3
"""Recalcule les chiffres cités dans la section 9 de l'article.

    chiffres.py <résultats pessimistes> [<résultats calibrés>] [<campagne réelle>]

Une ligne « clé = valeur » par chiffre, dans l'ordre du texte, pour comparer
deux campagnes (diff des sorties) et repérer les chiffres à mettre à jour.
W est apparié au régime strict de même graine et de même configuration.
"""
import csv, math, os, statistics as st, sys

T = 1.98   # quantile de Student, 99 degrés de liberté

def load(d, f):
    p = os.path.join(d, f)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []

def ci(v):
    v = list(v)
    if not v: return float('nan'), float('nan')
    m = st.mean(v)
    return m, (T * st.stdev(v) / math.sqrt(len(v)) if len(v) > 1 else 0.0)

CTX = ['modules', 'tiroirs', 'robots', 'think_s', 'delta_s', 'loss', 'defect', 'reliable',
       'fault_rate_h', 'fault_dur_s', 'intrus', 'dpan_s', 'calib']

def ctx(r): return tuple(r.get(k, '') for k in CTX)

def per_task(r): return (float(r['opens']) + float(r['closes'])) / float(r['tasks_done'])

def W(rows, sel):
    """W (%) apparié, pour les lignes `sel` ; le strict de même graine et contexte."""
    S = {(r['seed'],) + ctx(r): r for r in rows if r['regime'] == 'strict'}
    return ci(100 * (1 - per_task(r) / per_task(S[(r['seed'],) + ctx(r)]))
              for r in sel if (r['seed'],) + ctx(r) in S)

def where(rows, **kw):
    return [r for r in rows if all(str(r[k]) == str(v) for k, v in kw.items())]

def mean(rows, col): return ci(float(r[col]) for r in rows)

def tot(rows, col): return sum(float(r[col]) for r in rows)

out = []
def put(k, v, nd=1):
    if isinstance(v, tuple): out.append(f'{k} = {v[0]:.{nd}f} ± {v[1]:.{nd}f}')
    else: out.append(f'{k} = {v:.{nd}f}' if isinstance(v, float) else f'{k} = {v}')

def section(d, tag):
    nruns = 0
    for f in ['x1a_charge.csv', 'x1b_echelle.csv', 'x2_pertes.csv', 'x3_echeances.csv', 'x4_defaillants.csv',
              'x4b_pannes.csv', 'x4c_intrus.csv', 'x4d_dpan.csv', 'x6_registre.csv', 'x7_gardes.csv']:
        nruns += len(load(d, f))
    put(f'{tag}.exécutions_X1-X7', nruns, 0)
    allr = sum((load(d, f) for f in ['x1a_charge.csv', 'x1b_echelle.csv', 'x2_pertes.csv', 'x3_echeances.csv',
                                     'x4_defaillants.csv', 'x4b_pannes.csv', 'x4c_intrus.csv', 'x4d_dpan.csv',
                                     'x6_registre.csv', 'x7_gardes.csv']), [])
    put(f'{tag}.a1_fail_total', tot(allr, 'a1_fail'), 0)
    put(f'{tag}.deadlock_total', tot(allr, 'deadlock'), 0)

    x1 = load(d, 'x1a_charge.csv')
    for n in ['3', '6', '10', '15', '20', '30']:
        rho = f'{int(n)/15:.2f}'
        for g in ['need', 'avis', 'spec', 'global']:
            s = where(x1, robots=n, regime=g)
            put(f'{tag}.X1.rho{rho}.{g}.W', W(x1, s))
            if g in ('spec', 'global'): put(f'{tag}.X1.rho{rho}.{g}.R', mean(s, 'ruptures'))
            if g in ('need', 'avis'):
                put(f'{tag}.X1.rho{rho}.{g}.R_total', tot(s, 'ruptures'), 0)
                put(f'{tag}.X1.rho{rho}.{g}.I_total', tot(s, 'illegit'), 0)
                put(f'{tag}.X1.rho{rho}.{g}.C', ci(float(r['msgs_sent']) / float(r['obligations']) for r in s), 2)
        S = {r['seed']: r for r in where(x1, robots=n, regime='strict')}
        sn = where(x1, robots=n, regime='need')
        put(f'{tag}.X1.rho{rho}.strict.B', ci(100 * float(r['tasks_done']) / float(r['tasks_arrived']) for r in S.values()))
        put(f'{tag}.X1.rho{rho}.need.B', ci(100 * float(r['tasks_done']) / float(r['tasks_arrived']) for r in sn))
        dD = ci(float(r['degraded_s']) - float(S[r['seed']]['degraded_s']) for r in sn)
        base = st.mean(float(S[r['seed']]['degraded_s']) for r in sn)
        put(f'{tag}.X1.rho{rho}.need.dD_pct', (100 * dD[0] / base, 100 * dD[1] / base))
        put(f'{tag}.X1.rho{rho}.need.E', mean(sn, 'e_mean'), 2)
        put(f'{tag}.X1.rho{rho}.need.L', mean(sn, 'margin_mean_s'))
    x1b = load(d, 'x1b_echelle.csv')
    if x1b:
        ws = [W(x1b, where(x1b, robots=n, modules=m, regime='need'))[0]
              for n, m in {(r['robots'], r['modules']) for r in x1b}]
        put(f'{tag}.X1b.need.W_min', min(ws)); put(f'{tag}.X1b.need.W_max', max(ws))
        put(f'{tag}.X1b.R_total', tot(where(x1b, regime='need') + where(x1b, regime='avis'), 'ruptures'), 0)

    x2 = load(d, 'x2_pertes.csv')
    for l in ['0', '0.1', '0.2', '0.3', '0.4', '0.5']:
        s = where(x2, loss=l, regime='need')
        if not s: continue
        put(f'{tag}.X2.loss{l}.need.W', W(x2, s))
        put(f'{tag}.X2.loss{l}.need.U', mean(s, 'redundant'))
        put(f'{tag}.X2.loss{l}.R_total', tot(s + where(x2, loss=l, regime='avis'), 'ruptures'), 0)
        put(f'{tag}.X2.loss{l}.I_total', tot(s + where(x2, loss=l, regime='avis'), 'illegit'), 0)

    x3 = load(d, 'x3_echeances.csv')
    for dl in sorted({r['delta_s'] for r in x3}, key=float):
        s = where(x3, delta_s=dl, regime='need')
        put(f'{tag}.X3.delta{dl}.need.W', W(x3, s))
        put(f'{tag}.X3.delta{dl}.need.transferts', mean(s, 'transfers'), 0)
        for g in ['strict', 'need', 'avis']:
            put(f'{tag}.X3.delta{dl}.{g}.R', mean(where(x3, delta_s=dl, regime=g), 'ruptures'))

    # X4a étudie la violation de H1 sans pertes : les lignes à 20 % de pertes
    # du même fichier relèvent de la comparaison des registres (X6).
    x4 = [r for r in load(d, 'x4_defaillants.csv') if float(r['loss']) == 0]
    for p in sorted({r['defect'] for r in x4}, key=float):
        for g in ['strict', 'need']:
            s = where(x4, defect=p, regime=g)
            put(f'{tag}.X4a.p{p}.{g}.R', mean(s, 'ruptures'))
        s = where(x4, defect=p, regime='need')
        R = tot(s, 'ruptures')
        if R: put(f'{tag}.X4a.p{p}.need.pct_imput_defaillant', 100 * tot(s, 'ruptures_defector') / R)
        put(f'{tag}.X4a.p{p}.need.I_total', tot(s, 'illegit'), 0)
        if R: put(f'{tag}.X4a.p{p}.need.pct_registre_ok', 100 * tot(s, 'imputed_ok') / R)

    x4b = load(d, 'x4b_pannes.csv')
    for fd in sorted({r['fault_dur_s'] for r in x4b}, key=float):
        for g in ['strict', 'need', 'avis']:
            s = where(x4b, fault_dur_s=fd, regime=g)
            put(f'{tag}.X4b.panne{fd}.{g}.R', mean(s, 'ruptures'), 2)
        s = where(x4b, fault_dur_s=fd, regime='need') + where(x4b, fault_dur_s=fd, regime='avis')
        R = tot(s, 'ruptures')
        put(f'{tag}.X4b.panne{fd}.proposés.R_total', R, 0)
        if R:
            put(f'{tag}.X4b.panne{fd}.proposés.pct_chaine_panne', 100 * tot(s, 'ruptures_chain_faulty') / R)
            put(f'{tag}.X4b.panne{fd}.proposés.pct_impute_en_panne', 100 * tot(s, 'ruptures_faulty') / R)
    x4d = load(d, 'x4d_dpan.csv')
    for dp in sorted({r['dpan_s'] for r in x4d}, key=float):
        s = where(x4d, dpan_s=dp, regime='need')
        put(f'{tag}.X4d.dpan{dp}.need.R', mean(s, 'ruptures'), 2)
        put(f'{tag}.X4d.dpan{dp}.need.W', W(x4d, s))
    x4c = load(d, 'x4c_intrus.csv')
    for p in sorted({r['intrus'] for r in x4c}, key=float):
        s = where(x4c, intrus=p, regime='need') + where(x4c, intrus=p, regime='avis')
        put(f'{tag}.X4c.p{p}.proposés.R', mean(s, 'ruptures'))
        R = tot(s, 'ruptures')
        if R: put(f'{tag}.X4c.p{p}.pct_interceptees', 100 * tot(s, 'ruptures_intruded') / R)
        put(f'{tag}.X4c.p{p}.strict.R', mean(where(x4c, intrus=p, regime='strict'), 'ruptures'), 2)

    x6 = load(d, 'x6_registre.csv')
    for l in sorted({r['loss'] for r in x6}, key=float):
        for rel, col, name in [('0', 'origin_ok', 'sans'), ('0', 'imputed_ok', 'simple'), ('1', 'imputed_ok', 'fiable')]:
            s = where(x6, loss=l, reliable=rel, regime='need')
            R = tot(s, 'ruptures')
            if R: put(f'{tag}.X6.loss{l}.{name}', 100 * tot(s, col) / R)
        s0 = where(x6, loss=l, reliable='0', regime='need'); s1 = where(x6, loss=l, reliable='1', regime='need')
        if s0 and s1:
            c0 = st.mean(float(r['msgs_sent']) / float(r['obligations']) for r in s0)
            c1 = st.mean(float(r['msgs_sent']) / float(r['obligations']) for r in s1)
            put(f'{tag}.X6.loss{l}.surcout_fiable_msg_par_obl', c1 - c0)

    x7 = load(d, 'x7_gardes.csv')
    for l in ['0', '0.2']:
        for gd in ['full', 'optimistic', 'lazy']:
            s = where(x7, loss=l, guard=gd, regime='need')
            if not s: continue
            put(f'{tag}.X7.loss{l}.{gd}.W', W(x7, s))
            put(f'{tag}.X7.loss{l}.{gd}.R', mean(s, 'ruptures'))
            put(f'{tag}.X7.loss{l}.{gd}.I', mean(s, 'illegit'), 0)

    x5 = load(d, 'x5_distrib.csv')
    for m in ['2', '4', '6', '8']:
        S = {r['seed']: r for r in where(x5, magasiniers=m, regime='strict')}
        for g in ['need', 'avis']:
            s = where(x5, magasiniers=m, regime=g)
            if not s: continue
            put(f'{tag}.X5.m{m}.{g}.Bo', ci(100 * float(r['tasks_o_done']) / float(r['tasks_o']) for r in s))
            put(f'{tag}.X5.m{m}.{g}.restaurations_epargnees',
                ci(100 * (1 - float(r['restores']) / float(S[r['seed']]['restores'])) for r in s))
            put(f'{tag}.X5.m{m}.{g}.partiels', mean(s, 'partial'))
            put(f'{tag}.X5.m{m}.{g}.R_total', tot(s, 'ruptures'), 0)
            put(f'{tag}.X5.m{m}.{g}.U_total', tot(s, 'redundant'), 0)
            if 'phi_max_s' in s[0]:
                put(f'{tag}.X5.m{m}.{g}.phi_max', mean(s, 'phi_max_s'), 0)
                put(f'{tag}.X5.m{m}.{g}.phi_moy', mean(s, 'phi_mean_s'))
        if S and 'phi_max_s' in next(iter(S.values())):
            put(f'{tag}.X5.m{m}.strict.phi_max', mean(list(S.values()), 'phi_max_s'), 0)
            put(f'{tag}.X5.m{m}.strict.phi_moy', mean(list(S.values()), 'phi_mean_s'))
            put(f'{tag}.X5.m{m}.vie_max_obligation', max(float(r['ob_life_max_s']) for r in x5 if r['magasiniers'] == m), 0)
        sn, sa = where(x5, magasiniers=m, regime='need'), where(x5, magasiniers=m, regime='avis')
        if sn and sa:
            put(f'{tag}.X5.m{m}.ratio_msg_avis_need', tot(sa, 'msgs_sent') / tot(sn, 'msgs_sent'), 2)

    for f in ['x8_bail_charge.csv']:
        x8 = load(d, f)
        for n in ['3', '6', '10', '15', '20', '30']:
            rho = f'{int(n)/15:.2f}'
            for g in ['need', 'bail', 'bail-fixe', 'bail-ctrl']:
                s = where(x8, robots=n, regime=g)
                if not s: continue
                put(f'{tag}.X8.rho{rho}.{g}.W', W(x8, s))
                put(f'{tag}.X8.rho{rho}.{g}.R', mean(s, 'ruptures'), 2)
                put(f'{tag}.X8.rho{rho}.{g}.vie_max', mean(s, 'life_max_s'), 0)
                put(f'{tag}.X8.rho{rho}.{g}.C', st.mean(float(r['msgs_sent']) / float(r['obligations']) for r in s))
            put(f'{tag}.X8.rho{rho}.strict.vie_max', mean(where(x8, robots=n, regime='strict'), 'life_max_s'), 0)
    x8e = load(d, 'x8_bail_echeance.csv')
    for dl in sorted({r['delta_s'] for r in x8e}, key=float):
        for g in ['need', 'bail', 'bail-ctrl']:
            s = where(x8e, delta_s=dl, regime=g)
            if s:
                put(f'{tag}.X8.delta{dl}.{g}.R', mean(s, 'ruptures'), 2)
                put(f'{tag}.X8.delta{dl}.{g}.W', W(x8e, s))

    for res in ['0', '1']:
        for f, par in [(f'x9_res{res}_pertes.csv', 'loss'), (f'x9_res{res}_charge.csv', 'robots')]:
            x9 = load(d, f)
            for v in sorted({r[par] for r in x9}, key=float):
                for g in ['need', 'avis']:
                    s = where(x9, **{par: v, 'regime': g})
                    put(f'{tag}.X9.res{res}.{par}{v}.{g}.transferts', tot(s, 'transfers'), 0)
                    put(f'{tag}.X9.res{res}.{par}{v}.{g}.precond_viol', tot(s, 'precond_viol'), 0)
                    put(f'{tag}.X9.res{res}.{par}{v}.{g}.R_I', tot(s, 'ruptures') + tot(s, 'illegit'), 0)
                    put(f'{tag}.X9.res{res}.{par}{v}.{g}.W', W(x9, s))

def reel(d):
    R = load(d, 'resume.csv'); S = load(d, 'simulation.csv')
    if not R: return
    put('reel.taches', 3 * tot(where(R, regime='strict'), 'tasks_done'), 0)
    put('reel.transferts', tot(where(R, regime='need') + where(R, regime='avis'), 'transfers'), 0)
    put('reel.ruptures', tot(R, 'ruptures'), 0); put('reel.illegit', tot(R, 'illegit'), 0)
    put('reel.redondants', tot(R, 'redundant'), 0); put('sim_meme_graines.redondants', tot(S, 'redundant'), 0)
    for name, rows in [('reel', R), ('sim_meme_graines', S)]:
        for g in ['need', 'avis']:
            d_ = []
            for sd in sorted({r['seed'] for r in rows}):
                a = where(rows, seed=sd, regime=g)[0]; b = where(rows, seed=sd, regime='strict')[0]
                d_.append(100 * (1 - float(a['closes']) / float(b['closes'])))
            put(f'{name}.{g}.fermetures_epargnees', (st.mean(d_), 2.262 * st.stdev(d_) / math.sqrt(len(d_))))

if __name__ == '__main__':
    section(sys.argv[1], 'pess')
    if len(sys.argv) > 2: section(sys.argv[2], 'calib')
    if len(sys.argv) > 3: reel(sys.argv[3])
    print('\n'.join(out))
