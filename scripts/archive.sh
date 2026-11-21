#!/usr/bin/env bash
# Archive de dépôt (Zenodo) : code des expériences, scripts et résultats bruts.
# archive.sh [sortie.tar.gz]
set -euo pipefail
cd "$(dirname "$0")/.."
out="${1:-relaxation-experiments.tar.gz}"
tar --exclude='results/nuit' --exclude='results/reel/campagne' --exclude='build' \
    -czf "$out" CMakeLists.txt README.md configs domains src scripts results
echo "$(du -h "$out" | cut -f1) → $out"
