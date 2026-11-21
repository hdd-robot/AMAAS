#!/usr/bin/env bash
# X1a (charge), X1b (échelle), X2 (pertes), X7 (gardes) — 100 graines chacune.
set -euo pipefail
cd "$(dirname "$0")/.."
# OUT : dossier de sortie ; arguments supplémentaires : options communes à toutes les exécutions
# (ex. scripts/campaign1.sh --calib results/calib/charge --lambda 20 avec OUT=results/calibre)
OUT="${OUT:-results}"; mkdir -p "$OUT"
EXTRA=("$@")
R5=(strict need avis spec global)

# X1a — charge : robots par tiroir de 0,2 à 2, 5 modules de 3 tiroirs (15 tiroirs)
a=(); for n in 3 6 10 15 20 30; do for r in "${R5[@]}"; do a+=(-- --regime $r --robots $n); done; done
scripts/sweep.sh "$OUT"/x1a_charge.csv 100 "${EXTRA[@]}" --modules 5 --think 30 "${a[@]}"

# X1b — échelle à charge fixe (2 robots pour 3 tiroirs)
a=(); for sz in "2 1" "4 2" "10 5" "20 10" "40 20"; do set -- $sz
  for r in "${R5[@]}"; do a+=(-- --regime $r --robots $1 --modules $2); done; done
scripts/sweep.sh "$OUT"/x1b_echelle.csv 100 "${EXTRA[@]}" --think 30 "${a[@]}"

# X2 — pertes de messages
a=(); for l in 0 0.1 0.2 0.3 0.4 0.5; do for r in strict need avis; do a+=(-- --regime $r --loss $l); done; done
scripts/sweep.sh "$OUT"/x2_pertes.csv 100 "${EXTRA[@]}" --modules 5 --robots 10 --think 30 "${a[@]}"

# X7 — gardes de troncature (régime need), sans et avec pertes
a=(-- --regime strict -- --regime strict --loss 0.2)
for l in 0 0.2; do for g in full optimistic lazy; do a+=(-- --regime need --guard $g --loss $l); done; done
scripts/sweep.sh "$OUT"/x7_gardes.csv 100 "${EXTRA[@]}" --modules 5 --robots 10 --think 30 "${a[@]}"

# X4 — robots non coopératifs : acceptent, puis n'acquittent jamais
a=(); for p in 0 0.1 0.2 0.3 0.5; do
  for r in strict need avis; do a+=(-- --regime $r --defect $p); done
  a+=(-- --regime strict --defect $p --loss 0.2 -- --regime need --defect $p --loss 0.2)
done
scripts/sweep.sh "$OUT"/x4_defaillants.csv 100 "${EXTRA[@]}" --modules 5 --robots 10 --think 30 "${a[@]}"

# X6 — le tiers absent : registre non fiable ou fiable, sous pertes (20 % de non-coopératifs pour avoir des ruptures)
a=(); for l in 0 0.1 0.2 0.3 0.5; do for rel in 0 1; do for r in strict need; do
  a+=(-- --regime $r --loss $l --reliable $rel); done; done; done
scripts/sweep.sh "$OUT"/x6_registre.csv 100 "${EXTRA[@]}" --modules 5 --robots 10 --think 30 --defect 0.2 "${a[@]}"

# X3 — échéances serrées : δ de 15 à 120 s (accès de 5 à 15 s, fermeture 2 s, Δ_pan 5 s)
a=(); for d in 15 20 30 45 60 120; do for r in strict need avis; do a+=(-- --regime $r --delta $d); done; done
scripts/sweep.sh "$OUT"/x3_echeances.csv 100 "${EXTRA[@]}" --modules 5 --robots 10 --think 30 "${a[@]}"

# X4b — pannes (H2) : 6 pannes par heure et par robot, de 2 à 40 s (Δ_pan = 5 s)
a=(); for d in 0 2 5 10 20 40; do for r in strict need avis; do a+=(-- --regime $r --fault-rate 6 --fault-dur $d); done; done
scripts/sweep.sh "$OUT"/x4b_pannes.csv 100 "${EXTRA[@]}" --modules 5 --robots 10 --think 30 "${a[@]}"

# X4c — intrus (H6) : à la remise au successeur, le tiroir est occupé 30 s avec la probabilité p
a=(); for p in 0 0.05 0.1 0.2 0.4; do for r in strict need avis; do a+=(-- --regime $r --intrus $p --intrus-dur 30); done; done
scripts/sweep.sh "$OUT"/x4c_intrus.csv 100 "${EXTRA[@]}" --modules 5 --robots 10 --think 30 "${a[@]}"

# X4d — sensibilité à Δ_pan sous pannes de 20 s
a=(); for dp in 5 10 20 30; do for r in strict need; do a+=(-- --regime $r --fault-rate 6 --fault-dur 20 --dpan $dp); done; done
scripts/sweep.sh "$OUT"/x4d_dpan.csv 100 "${EXTRA[@]}" --modules 5 --robots 10 --think 30 "${a[@]}"

# X5 — distributeur : 10 agents dont m magasiniers (scénario pessimiste seulement)
if [[ ${#EXTRA[@]} -eq 0 ]]; then
  a=(); for r in strict need avis; do a+=(-- --regime $r); done
  for m in 2 4 6 8; do
    BIN=distrib_sim scripts/sweep.sh "$OUT"/x5_m$m.csv 100 --magasiniers $m --ouvriers $((10 - m)) "${a[@]}"
  done
  { head -1 "$OUT"/x5_m2.csv; for m in 2 4 6 8; do tail -n +2 "$OUT"/x5_m$m.csv; done; } > "$OUT"/x5_distrib.csv
  rm "$OUT"/x5_m?.csv
fi

# X8 — référence à bail renouvelé contre transfert d'obligation (scénario pessimiste seulement)
if [[ ${#EXTRA[@]} -eq 0 ]]; then
  a=(); for n in 3 6 10 15 20 30; do for r in strict need bail bail-fixe bail-ctrl; do a+=(-- --regime $r --robots $n); done; done
  scripts/sweep.sh "$OUT"/x8_bail_charge.csv 100 --modules 5 --think 30 "${a[@]}"
  a=(); for d in 20 30 45 60 120; do for r in strict need bail bail-fixe bail-ctrl; do a+=(-- --regime $r --delta $d); done; done
  scripts/sweep.sh "$OUT"/x8_bail_echeance.csv 100 --modules 5 --robots 10 --think 30 "${a[@]}"
fi

# X9 — réalisation de l'atomicité : précondition vérifiée à chaque acceptation, sans et avec règle de résolution
if [[ ${#EXTRA[@]} -eq 0 ]]; then
  for res in 0 1; do
    a=(); for l in 0 0.1 0.2 0.3 0.5; do for r in strict need avis; do a+=(-- --regime $r --loss $l --resolve $res); done; done
    scripts/sweep.sh "$OUT"/x9_res${res}_pertes.csv 100 --modules 5 --robots 10 --think 30 "${a[@]}"
    a=(); for n in 3 6 10 15 20 30; do for r in strict need avis; do a+=(-- --regime $r --robots $n --resolve $res); done; done
    scripts/sweep.sh "$OUT"/x9_res${res}_charge.csv 100 --modules 5 --think 30 "${a[@]}"
  done
fi
