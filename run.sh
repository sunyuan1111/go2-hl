#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"
export OPENBLAS_NUM_THREADS=1
mkdir -p out
case "${1:-check}" in
 check) bash build.sh; bash build_arena.sh; python verify.py ;;
 bridge-check)
    mkdir -p out/offline
    g++ -std=c++17 -O3 -shared -fPIC real/v0_bridge.cpp -o out/offline/libv0_policy.so
    python bridge_sim.py ;;
 long-eval)
    mj=$(python -c 'import mujoco,os;print(os.path.dirname(mujoco.__file__))')
    g++ -std=c++17 -O3 -Wall real/arena_long.cpp -I"$mj/include" "$mj"/libmujoco.so.* -Wl,-rpath,"$mj" -o out/arena_long
    shift
    python long_eval.py "$@" ;;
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
 *) echo "usage: bash run.sh check|bridge-check|long-eval|serve|eval|replay|search|terrain-check|terrain-search|terrain-eval"; exit 1 ;;
esac
