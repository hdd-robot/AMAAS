*[English version](README.md)*

# Expériences — retrait d'actions de restauration sous décharge épistémique

Code des expériences de la section 9 de l'article. Les
agents tournent sur **gAgent** et planifient avec **S-Planner**, utilisé à
travers `gAgent::gagent_splanner`. gAgent offre deux modes pour un même code
d'agent : la **simulation** (un processus, temps virtuel, exécutions
rejouables à partir de la graine) et le **mode réel** (un processus par
agent, messages ZeroMQ).

## Dépendances

- S-Planner 0.1 (<https://codeberg.org/hdd-robot/S-Planner>, révision
  `f7946a2`), installé avec `cmake --install` (`find_package(S-Planner)`).
- gAgent 2.0 (<https://codeberg.org/hdd-robot/gAgent>, révision `ae33e94`,
  sous licence GPL-3.0 depuis la version 2.0.0),
  compilé avec `-DGAGENT_WITH_SPLANNER=ON` puis installé avec
  `cmake --install`, qui produit le kit `dist/` ; on l'indique avec
  `-DGAGENT_DIST=<gAgent>/dist`.

## Compiler et vérifier

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DGAGENT_DIST=<gAgent>/dist
cmake --build build -j
./build/smoke        # plan strict, analyse causale, plan tronqué
```

`smoke` vérifie toute la chaîne sur le casier. Il calcule d'abord le plan
strict `ouvrir, acceder, fermer`. Il constate ensuite que `fermer` est
retirable relativement au seul but propre, ce qui correspond au test
(R1)–(R3). Il valide enfin le plan tronqué, ce qui correspond à (A1).

## Programmes

| Programme | Rôle |
|---|---|
| `casier_sim` | casier (X1–X4, X6–X8) ; simulation, ou mode réel avec `--real <dossier>` |
| `distrib_sim` | distributeur (X5) |
| `calibrage` | mesure de Δ_com et Δ_plan en mode réel (section 9.5) |
| `smoke` | test de bout en bout de la chaîne de planification |

### Casier (`casier_sim`)

Il y a M modules de T tiroirs. Ouvrir un tiroir exige que ses voisins dans
le même module soient fermés. N robots reçoivent des tâches selon un
processus de Poisson. Les tâches sont tirées de la graine, donc identiques
d'un régime à l'autre : les mesures sont appariées.

```bash
./build/casier_sim --header
./build/casier_sim --seed 1 --regime need --modules 5 --tiroirs 3 --robots 10 --think 30
```

Options principales : `--regime strict|need|avis|spec|global|bail|bail-fixe|bail-ctrl`,
`--guard full|optimistic|lazy` (X7), `--modules`, `--tiroirs`, `--robots`,
`--think` (s entre tâches d'un robot), `--delta` (échéance, s), `--dpan` (s),
`--loss` (X2, X6), `--lambda` (ms, avis), `--defect`, `--fault-rate`,
`--fault-dur`, `--intrus`, `--intrus-dur` (X4), `--reliable` (X6),
`--calib <préfixe>` (scénario calibré), `--resolve 1` (règle de résolution des offres, X9), `--scale` et `--real <dossier>`
(mode réel), `--trace fichier.jsonl`.

### Distributeur (`distrib_sim`)

Stations de C emplacements ; des magasiniers sortent des boîtes et
restaurent, des ouvriers déposent des boîtes en reprenant les obligations.
Options : `--regime strict|need|avis`, `--magasiniers`, `--ouvriers`,
`--stations`, `--capacity`, `--think-m`, `--think-o`, `--loss`.
Colonnes ajoutées : `ob_life_max_s` (plus longue vie d'une obligation), `phi_max_s` et `phi_mean_s` (épisodes de dégradation continue d'une station).

## Campagnes

```bash
scripts/campaign1.sh                                   # scénario pessimiste → results/
OUT=results/calibre scripts/campaign1.sh --calib results/calib/charge --lambda 20
scripts/campaign_reel.sh                               # mode réel, 10 graines → results/reel/campagne
scripts/nuit.sh                                        # tout, puis comparaison aux résultats existants
```

Balayage d'une configuration et agrégation :

```bash
scripts/sweep.sh results/x1.csv 100 --modules 5 --robots 10 --think 30 \
    -- --regime strict -- --regime need -- --regime avis -- --regime spec -- --regime global
BIN=distrib_sim scripts/sweep.sh results/x5.csv 100 --magasiniers 4 --ouvriers 6 \
    -- --regime strict -- --regime need
python3 scripts/aggregate.py results/x1.csv --by regime
```

| Script | Rôle |
|---|---|
| `sweep.sh` | exécutions en parallèle sur les graines (`BIN` choisit le programme) |
| `aggregate.py`, `table.py` | moyennes et IC à 95 %, W apparié au régime strict |
| `figdata.py` | données des figures de l'article |
| `calib_stats.py` | statistiques du calibrage |
| `real_monitor.py` | reconstruction hors ligne de l'état normatif en mode réel |
| `compare_nuit.py` | comparaison d'une campagne reproduite aux résultats existants |
| `archive.sh` | archive de dépôt (code, scripts, résultats bruts) |

Colonnes principales produites par `casier_sim` :

| Colonne | Contenu |
|---|---|
| `opens`, `closes` | actions physiques |
| `transfers` | acceptations |
| `truncations` | actions d'acquittement retirées |
| `redundant` | acquittements par un autre que le débiteur (U) |
| `ruptures`, `imputed_ok` | violations de V2, et celles où le registre désigne le bon débiteur |
| `origin_ok` | ruptures où l'auteur de la perturbation est le débiteur (tiers sans registre, X6) |
| `illegit` | troncatures alors que l'agent est encore débiteur (I) |
| `a1_fail` | plans tronqués invalides |
| `degraded_s` | D |
| `e_mean`, `margin_mean_s` | E, L |
| `msgs_sent`, `msgs_dropped` | messages envoyés et perdus (C = messages par obligation) |
| `life_max_s` | plus longue durée pendant laquelle une obligation reste pendante (X8) |
| `lease_late` | fermetures après l'expiration du bail du porteur (X8) |
| `precond_viol`, `accept_void` | acceptations dont le proposant n'est plus débiteur, ou portant sur une obligation déjà acquittée (X9) |

## Organisation

```
domains/        domaines PDDL (casier, distributeur)
src/xp/         un programme par expérience (simulateurs, calibrage, smoke)
scripts/        campagnes, agrégation, figures, moniteur du mode réel, archive
results/        résultats bruts (non versionnés, sauf results/calib/)
```

## Expériences (section 9.7)

| Exp. | QR | Paramètre varié | Prédiction |
|---|---|---|---|
| calibrage | — | mode réel : latences, temps de décision | fixe Δ_com, Δ_plan, λ |
| X1 | QR5 | charge ρ ; échelle N à charge fixe | W > 0, R = 0 ; le spéculatif a R > 0 |
| X2 | QR4, QR5 | pertes de 0 à 50 % | R = 0 ; U croît, W tend vers le strict |
| X3 | QR5 | échéance δ | R = 0 tant que H0 tient ; moins de transferts |
| X4 | QR4 | non-coopératifs, pannes au-delà de Δ_pan, intrusions | R > 0, chaque rupture imputée au débiteur |
| X5 | QR5 | proportion de magasiniers (`BIN=distrib_sim`) | B supérieur au strict |
| X6 | QR3 | registre absent, simple ou fiable ; pertes | le tiers identifie le débiteur avec un registre fiable |
| X7 | QR2 | garde complète, optimiste ou paresseuse | R = 0 seulement avec la garde complète |
| X9 | QR4 | règle de résolution des offres ; pertes, charge | avec la règle, aucune acceptation dont le proposant n'est plus débiteur |
| X8 | QR4, QR5 | bail renouvelé, fixe ou contrôlé (`bail`, `bail-fixe`, `bail-ctrl`) contre transfert ; charge, échéance | sans contrôle d'admission, R > 0 au regard de l'échéance initiale ; avec, R = 0 |

Protocole : 100 graines par configuration, moyenne et IC à 95 %, mêmes
graines pour tous les régimes ; toute exécution simulée est rejouable à
partir de sa graine.

## Licence

GPL-3.0-or-later (voir `LICENSE`).
