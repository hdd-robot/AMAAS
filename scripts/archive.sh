#!/usr/bin/env bash
# Archive de dépôt (Zenodo) : code des expériences, scripts et résultats bruts.
# archive.sh [sortie.tar.gz]
set -euo pipefail
cd "$(dirname "$0")/.."
out="${1:-relaxation-experiments.tar.gz}"
# Résultats : la campagne v3 citée dans l'article et le calibrage dont dépend
# le scénario calibré.
tar --exclude='build' \
    -czf "$out" CMakeLists.txt LICENSE README.md README.fr.md domains src scripts results/v3 results/calib
echo "$(du -h "$out" | cut -f1) → $out"
