#!/usr/bin/env bash
# Run from a full Git clone in a Linux environment with requirements installed.
# All simulation outputs are confined to an isolated temporary checkout.
set -euo pipefail
cd "$(dirname "$0")"
mode=${1:-quick}
case "$mode" in quick|full) ;; *) echo "usage: bash reproduce.sh [quick|full]" >&2; exit 2 ;; esac
export OPENBLAS_NUM_THREADS=1
src=$(git rev-parse --show-toplevel)
rev=$(git rev-parse HEAD)
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
git clone -q --no-hardlinks --no-checkout "$src" "$tmp/repo"
cd "$tmp/repo"
git checkout --quiet --detach "$rev"
echo "Checking committed revision $rev ($mode)"
sha256sum -c records/real/SHA256SUMS
python audit_logs.py --check > /dev/null
bash run.sh check
bash run.sh terrain-check
python avoid_check.py
bash run.sh bridge-check
bash run.sh replay
if [[ "$mode" == full ]]; then
    bash run.sh long-eval --check
    bash run.sh eval
    bash run.sh terrain-eval
    python avoid.py 48025 40 out/avoid-repeat.json
    cmp records/avoid/avoid-test.json out/avoid-repeat.json
    bash run.sh terrain-search
    bash run.sh search
    mkdir out/flat30
    cp records/flat30/check.py.txt out/flat30/check.py
    PYTHONPATH=. python out/flat30/check.py >out/flat30/results.txt
    for f in normal.json push.json results.txt; do
        cmp "records/flat30/$f" "out/flat30/$f"
    done
    python - <<'PY'
import json
from pathlib import Path

def check(original, reproduced, ignore=None):
    a, b = (json.loads(Path(f).read_text()) for f in (original, reproduced))
    if ignore:
        a.pop(ignore)
        b.pop(ignore)
    if a != b:
        raise SystemExit(f'Output mismatch for {original}')
    print(f'Matched {original}')

check('records/report.json', 'out/report.json', 'git')
check('records/limits.json', 'out/limits.json')
check('records/terrain/held.json', next(Path('out').glob('terrain-*.json')), 'commit')
for name in ('flat', 'robust', 'reflex'):
    check(f'configs/{name}.json', f'out/{name}.json')
PY
fi
echo "PASS $mode $rev"
