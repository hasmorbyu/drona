#!/usr/bin/env bash
set -eu
for run in "$@"; do
  ev=evidence/evaluator/phase3/${run##*/}
  test -f "$run/result.json" || continue
  test ! -e "$ev/exploration.json" || continue
  python3 tests/phase3_metrics.py --kind exploration --run "$run" --evaluator "$ev" --thresholds tests/phase3_acceptance.json --output "$ev/exploration.json" >/dev/null || echo "Failed $run"
  python3 -c 'import sys,json; d=json.load(open(sys.argv[1])); print(sys.argv[1],d["pass"],d.get("failed_checks",d.get("error")))' "$ev/exploration.json"
done
