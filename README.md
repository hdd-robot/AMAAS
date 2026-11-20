# Expériences — libération d'obligations résiduelles

Code des expériences de la section 8 de l'article (`../main.tex`).
Les agents tournent sur **gAgent** (mode simulation, temps virtuel,
graines) et planifient avec **S-Planner**, utilisé à travers
`gAgent::gagent_splanner`.

## Dépendances

- gAgent 2.0 : le kit `dist/` du dépôt local
  (`~/Nextcloud/lab/gAgent/dist`, modifiable avec `-DGAGENT_DIST=…`).
- S-Planner : installé dans `/usr/local` (`find_package(S-Planner)`).

## Compiler et vérifier

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/smoke        # plan strict, analyse causale, plan tronqué
```

`smoke` vérifie toute la chaîne sur le casier. Il calcule d'abord le plan
strict `ouvrir, acceder, fermer`. Il constate ensuite que `fermer` est
retirable relativement au seul but propre, ce qui correspond au test
(R1)–(R3). Il valide enfin le plan tronqué, ce qui correspond à (A1).

## Simulateur du casier (`casier_sim`)

Il y a M modules de T tiroirs. Ouvrir un tiroir exige que ses voisins dans
le même module soient fermés. N robots reçoivent des tâches selon un
processus de Poisson. Les tâches sont tirées de la graine, donc identiques
d'un régime à l'autre : les mesures sont appariées.

```bash
./build/casier_sim --header
./build/casier_sim --seed 1 --regime need --modules 5 --tiroirs 3 --robots 10 --think 30
```

Options : `--regime strict|need|avis|spec|global`, `--guard full|optimistic|lazy` (X7),
`--modules`, `--tiroirs`, `--robots`, `--think` (s entre tâches d'un robot),
`--arrivals` (s), `--delta` (échéance, s), `--dpan` (s), `--loss` (X2),
`--lambda` (ms, avis), `--trace fichier.jsonl`.

Balayage et agrégation :

```bash
scripts/sweep.sh results/x1.csv 100 --modules 5 --robots 10 --think 30 \
    -- --regime strict -- --regime need -- --regime avis -- --regime spec -- --regime global
python3 scripts/aggregate.py results/x1.csv --by regime
```

Colonnes produites :

| Colonne | Contenu |
|---|---|
| `opens`, `closes` | actions physiques |
| `transfers` | acceptations |
| `truncations` | actions d'acquittement retirées |
| `redundant` | acquittements par un autre que le débiteur (U) |
| `ruptures`, `imputed_ok` | violations de V2, et celles où le registre désigne le bon débiteur |
| `illegit` | troncatures alors que l'agent est encore débiteur |
| `a1_fail` | plans tronqués invalides |
| `degraded_s` | D |
| `e_mean` | E |
| `msgs_sent`, `msgs_dropped` | messages envoyés et perdus |

## Organisation

```
domains/        domaines PDDL (casier, distributeur)
src/common/     moniteur (V1, V2, métriques), registre public, traces
src/agents/     agents des cinq régimes (strict, need, avis, spéculatif, global)
src/xp/         un programme par expérience
configs/        paramètres de chaque configuration (annexe A2)
scripts/        balayage des graines, agrégation, figures
results/        traces JSONL et tableaux (non versionné)
```

## Expériences prévues (section 8.7)

| Exp. | QR | Paramètre varié | Prédiction |
|---|---|---|---|
| calibrage | — | mode réel : latences, temps de décision | fixe Δ_com, Δ_plan, λ |
| X1 | QR5 | n_A, λ_A (casier) | W > 0, R = 0 ; le spéculatif a R > 0 |
| X2 | QR4, QR5 | pertes de 0 à 50 % | R = 0 ; U croît, W tend vers le strict |
| X3 | QR5 | marge d − t − WCET | R = 0 ; moins de transferts |
| X4 | QR4 | pannes au-delà de Δ_pan, violations de H6 | R > 0, chaque rupture imputée au bon débiteur |
| X5 | QR5 | proportion de magasiniers (distributeur, `BIN=distrib_sim`) | B supérieur au strict |
| X6 | QR3 | avec ou sans registre public | le tiers identifie le débiteur avec registre, pas sans |
| X7 | QR2 | garde complète, optimiste ou paresseuse | R = 0 seulement avec la garde complète |

Protocole : 100 graines par configuration, moyenne et IC à 95 %, mêmes
graines pour tous les régimes ; toute exécution est rejouable à partir de sa graine.
