#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
mkdir -p out
case "${1:-check}" in
 check) bash build.sh; python verify.py ;;
 serve) exec python serve.py ;;
 eval) python evaluate.py; python limits.py; python export.py ;;
 replay) cp records/{report,limits}.json out/; python export.py ;;
 search) for name in flat robust reflex; do python research.py "$name"; done ;;
 *) echo "usage: bash run.sh check|serve|eval|replay|search"; exit 1 ;;
esac
