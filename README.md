*[Version française](README.fr.md)*

# AMAAS — Dropping restoration actions under epistemic discharge

Experiment code for the article *When May an Agent Drop a Restoration
Action? Epistemic Discharge and Guarantees for Absent Third Parties*
(Section 9). Agents run on **gAgent** and plan with **S-Planner**, through
`gAgent::gagent_splanner`. gAgent offers two modes for the same agent code:
**simulation** (one process, virtual time, runs replayable from their seed)
and **real mode** (one process per agent, ZeroMQ messages).

## Dependencies

- S-Planner 0.1 (<https://codeberg.org/hdd-robot/S-Planner>, revision
  `f7946a2`), installed with `cmake --install` (`find_package(S-Planner)`).
- gAgent 2.0 (<https://codeberg.org/hdd-robot/gAgent>, revision `ae33e94`,
  under GPL-3.0 since version 2.0.0),
  built with `-DGAGENT_WITH_SPLANNER=ON` then installed with
  `cmake --install`, which produces the `dist/` kit; pass it with
  `-DGAGENT_DIST=<gAgent>/dist`.
- Python 3 for the aggregation scripts.

## Build and check

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DGAGENT_DIST=<gAgent>/dist
cmake --build build -j
./build/smoke        # strict plan, causal analysis, truncated plan
```

`smoke` checks the whole chain on the locker domain. It first computes the
strict plan `ouvrir, acceder, fermer` (open, access, close). It then finds
that `fermer` is droppable with respect to the agent's own goal alone, which
is the (R1)–(R3) test. Finally it validates the truncated plan, which is (A1).

## Programs

| Program | Role |
|---|---|
| `casier_sim` | locker (X1–X4, X6–X8); simulation, or real mode with `--real <dir>` |
| `distrib_sim` | dispenser (X5) |
| `calibrage` | measures Δ_com and Δ_plan in real mode (Section 9.5) |
| `smoke` | end-to-end test of the planning chain |

### Locker (`casier_sim`)

There are M modules of T drawers. Opening a drawer requires its neighbours
in the same module to be closed. N robots receive tasks from a Poisson
process. Tasks are drawn from the seed, hence identical across regimes:
measurements are paired.

```bash
./build/casier_sim --header
./build/casier_sim --seed 1 --regime need --modules 5 --tiroirs 3 --robots 10 --think 30
```

Main options: `--regime strict|need|avis|spec|global|bail|bail-fixe|bail-ctrl`,
`--guard full|optimistic|lazy` (X7), `--modules`, `--tiroirs` (drawers),
`--robots`, `--think` (s between a robot's tasks), `--delta` (deadline, s),
`--dpan` (s), `--loss` (X2, X6), `--lambda` (ms, notice), `--defect`,
`--fault-rate`, `--fault-dur`, `--intrus`, `--intrus-dur` (X4), `--reliable`
(X6), `--calib <prefix>` (calibrated scenario), `--resolve 1` (offer
resolution rule, X9), `--scale` and `--real <dir>` (real mode),
`--trace file.jsonl`.

### Dispenser (`distrib_sim`)

Stations of C slots; storekeepers take boxes out and restore, workers drop
boxes and take over obligations. Options: `--regime strict|need|avis`,
`--magasiniers` (storekeepers), `--ouvriers` (workers), `--stations`,
`--capacity`, `--think-m`, `--think-o`, `--loss`. Extra columns:
`ob_life_max_s` (longest life of an obligation), `phi_max_s` and
`phi_mean_s` (episodes of continuous degradation of a station).

## Campaigns

```bash
scripts/campaign1.sh                                   # pessimistic scenario → results/
OUT=results/calibre scripts/campaign1.sh --calib results/calib/charge --lambda 20
scripts/campaign_reel.sh                               # real mode, 10 seeds → results/reel/campagne
scripts/nuit.sh                                        # everything, then comparison with existing results
```

Sweeping a configuration and aggregating:

```bash
scripts/sweep.sh results/x1.csv 100 --modules 5 --robots 10 --think 30 \
    -- --regime strict -- --regime need -- --regime avis -- --regime spec -- --regime global
BIN=distrib_sim scripts/sweep.sh results/x5.csv 100 --magasiniers 4 --ouvriers 6 \
    -- --regime strict -- --regime need
python3 scripts/aggregate.py results/x1.csv --by regime
```

| Script | Role |
|---|---|
| `sweep.sh` | parallel runs over seeds (`BIN` selects the program) |
| `aggregate.py`, `table.py` | means and 95 % CI, W paired with the strict regime |
| `chiffres.py` | recomputes the figures quoted in the article from a campaign |
| `figdata.py` | data for the article's figures |
| `calib_stats.py` | calibration statistics |
| `real_monitor.py` | offline reconstruction of the normative state in real mode |
| `compare_nuit.py` | compares a reproduced campaign with existing results |
| `archive.sh` | deposit archive (code, scripts, raw results) |

Main columns produced by `casier_sim`:

| Column | Content |
|---|---|
| `opens`, `closes` | physical actions |
| `transfers` | acceptances |
| `truncations` | discharge actions dropped |
| `redundant` | discharges by someone other than the debtor (U) |
| `ruptures`, `imputed_ok` | violations of V2, and those where the registry names the right debtor |
| `origin_ok` | ruptures whose disturber is the debtor (third party without registry, X6) |
| `illegit` | truncations while the agent is still the debtor (I) |
| `a1_fail` | invalid truncated plans |
| `degraded_s` | D |
| `e_mean`, `margin_mean_s` | E, L |
| `msgs_sent`, `msgs_dropped` | messages sent and lost (C = messages per obligation) |
| `life_max_s` | longest time an obligation stays pending (X8) |
| `lease_late` | closings after the holder's lease expired (X8) |
| `precond_viol`, `accept_void` | acceptances whose proposer is no longer the debtor, or about an already discharged obligation (X9) |

## Layout

```
domains/        PDDL domains (locker, dispenser)
src/xp/         one program per experiment (simulators, calibration, smoke)
scripts/        campaigns, aggregation, figures, real-mode monitor, archive
results/        raw results (not versioned, except results/calib/)
```

The raw results of the campaigns, the calibration measurements and the
real-mode logs are archived on Zenodo (DOI given in the article).

## Experiments (Section 9.7)

| Exp. | RQ | Varied parameter | Prediction |
|---|---|---|---|
| calibration | — | real mode: latencies, decision times | sets Δ_com, Δ_plan, λ |
| X1 | RQ5 | load ρ; scale N at fixed load | W > 0, R = 0; speculative has R > 0 |
| X2 | RQ4, RQ5 | losses from 0 to 50 % | R = 0; U grows, W tends to strict |
| X3 | RQ5 | deadline δ | R = 0 while H0 holds; fewer transfers |
| X4 | RQ4 | non-cooperative agents, faults beyond Δ_pan, intrusions | R > 0, each rupture imputed to the debtor |
| X5 | RQ5 | share of storekeepers (`BIN=distrib_sim`) | B above strict |
| X6 | RQ3 | registry absent, simple or reliable; losses | the third party identifies the debtor with a reliable registry |
| X7 | RQ2 | full, optimistic or lazy guard | R = 0 only with the full guard |
| X8 | RQ4, RQ5 | renewed, fixed or controlled lease (`bail`, `bail-fixe`, `bail-ctrl`) vs transfer; load, deadline | without admission control, R > 0 w.r.t. the initial deadline; with it, R = 0 |
| X9 | RQ4 | offer resolution rule; losses, load | with the rule, no acceptance whose proposer is no longer the debtor |

Protocol: 100 seeds per configuration, mean and 95 % CI, same seeds for
all regimes; every simulated run is replayable from its seed.

## License

GPL-3.0-or-later (see `LICENSE`).
