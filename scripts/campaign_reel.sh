#!/usr/bin/env bash
# Campagne en mode réel : un processus par agent, ZeroMQ, temps réel accéléré
# d'un facteur 10 (--scale 0.1). Exécutions en séquence : deux exécutions
# simultanées partageraient les mêmes noms d'agents.
set -euo pipefail
cd "$(dirname "$0")/.."
OUT="${OUT:-results/reel/campagne}"; SEEDS="${SEEDS:-1 2 3 4 5 6 7 8 9 10}"; mkdir -p "$OUT"
for s in $SEEDS; do for r in strict need avis; do
  d="$OUT/s${s}_${r}"; rm -rf "$d"; mkdir -p "$d"
  ./build/casier_sim --real "$d" --seed $s --regime $r --robots 10 --modules 5 --think 30 --scale 0.1 \
      > "$d/stdout.txt" 2>&1
  echo "fini $d"
done; done
python3 scripts/real_monitor.py "$OUT"/s* > "$OUT/resume.csv"
# Même configuration en simulation, pour comparaison
./build/casier_sim --header > "$OUT/simulation.csv"
for s in $SEEDS; do for r in strict need avis; do
  ./build/casier_sim --seed $s --regime $r --robots 10 --modules 5 --think 30 --scale 0.1 >> "$OUT/simulation.csv"
done; done
