#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
mkdir -p out
case "${1:-check}" in
 check) bash build.sh; bash build_arena.sh; python verify.py ;;
 terrain-check) bash build.sh; python terrain_check.py ;;
 terrain-search)
    bash build.sh
    tag="discovery-$(date +%s)"
    python discover.py "$tag" 121 9
    python freeze.py "out/$tag.json" > "out/$tag.hpp"
    diff -u selected.hpp "out/$tag.hpp" ;;
 terrain-eval)
    bash build.sh
    tag="terrain-$(date +%s)"
    python terrain.py test "$tag" 0 1 4 5
    python terrain_stats.py "out/$tag.json" ;;
 serve) exec python serve.py ;;
 eval) python evaluate.py; python limits.py; python export.py ;;
 replay) cp records/{report,limits}.json out/; python export.py ;;
 search) for name in flat robust reflex; do python research.py "$name"; done ;;
 *) echo "usage: bash run.sh check|serve|eval|replay|search|terrain-check|terrain-search|terrain-eval"; exit 1 ;;
esac
