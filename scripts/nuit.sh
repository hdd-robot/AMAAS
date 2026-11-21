#!/usr/bin/env bash
# Campagne de nuit : reproduction complète des campagnes simulées avec le code
# courant, puis mode réel sur 10 graines (après, pour ne pas partager le CPU).
set -uo pipefail
cd "$(dirname "$0")/.."
L="${L:-results/nuit}"; mkdir -p "$L"
log() { echo "$(date +%H:%M:%S) $*" | tee -a "$L/journal.txt"; }
log "début"
OUT=$L/pessimiste scripts/campaign1.sh > "$L/pessimiste.log" 2>&1; log "pessimiste fini ($?)"
OUT=$L/calibre scripts/campaign1.sh --calib results/calib/charge --lambda 20 > "$L/calibre.log" 2>&1; log "calibré fini ($?)"
OUT=$L/reel SEEDS="$(seq -s ' ' 1 10)" scripts/campaign_reel.sh > "$L/reel.log" 2>&1; log "réel fini ($?)"
python3 scripts/compare_nuit.py "$L" > "$L/comparaison.txt" 2>&1; log "comparaison écrite ($?)"
