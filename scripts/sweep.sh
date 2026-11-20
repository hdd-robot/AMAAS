#!/usr/bin/env bash
# Balayage : sweep.sh <sortie.csv> <graines> <options communes…> -- <config 1> -- <config 2> …
# Chaque config est une liste d'options de casier_sim (ex. --regime need --robots 10).
# BIN=distrib_sim pour le distributeur (défaut : casier_sim).
# Exemple :
#   scripts/sweep.sh results/x1.csv 100 --modules 5 --think 30 \
#       -- --regime strict -- --regime need -- --regime avis -- --regime spec -- --regime global
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
bin="$here/build/${BIN:-casier_sim}"
out="$1"; seeds="$2"; shift 2
common=()
while [[ $# -gt 0 && "$1" != "--" ]]; do common+=("$1"); shift; done
configs=()
cur=""
while [[ $# -gt 0 ]]; do
  if [[ "$1" == "--" ]]; then [[ -n "$cur" ]] && configs+=("$cur"); cur=""; else cur+=" $1"; fi
  shift
done
[[ -n "$cur" ]] && configs+=("$cur")
jobs="${JOBS:-$(nproc)}"
"$bin" --header > "$out"
for c in "${configs[@]}"; do
  for s in $(seq 1 "$seeds"); do
    echo "$bin --seed $s ${common[*]} $c"
  done
done | xargs -P "$jobs" -I{} sh -c '{}' >> "$out"
echo "$(($(wc -l < "$out") - 1)) exécutions → $out"
