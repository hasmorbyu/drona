"""Aggregate frozen independent verdicts, including failed attempts."""
import argparse
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def summarize(path, expected):
    data = json.loads(path.read_bytes())
    checks = data.get('checks', {})
    guard = data.get('geometric_guard_clearance', {})
    goals = data.get('goals', {})
    row = dict(run=path.parent.name, kind=data.get('kind'), checks=len(checks),
               failures=[k for k,v in checks.items() if v is not True],
               error=data.get('error'), reached=goals.get('reached'),
               expected=goals.get('expected'), max_error_m=goals.get('maximum_endpoint_error_m'),
               guard_m=guard.get('min_guard_circle_clearance_m'),
               plan_max_s=data.get('plans',{}).get('elapsed_max_s'),
               verdict_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    row['passed'] = bool(data.get('pass') is True and checks and not row['failures']
                         and data.get('thresholds_sha256') == expected)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', nargs='+')
    args = parser.parse_args()
    criteria = json.loads((ROOT/'tests/phase3_acceptance.json').read_text())
    if criteria['status'] != 'frozen':
        parser.error('expected frozen thresholds')
    expected = hashlib.sha256(json.dumps(criteria, sort_keys=True).encode()).hexdigest()
    rows = []
    for name in args.runs:
        if Path(name).name != name or name == '..':
            parser.error('supply individual run names')
        path = ROOT/'evidence/evaluator/phase3'/name/'navigation-verdict.json'
        rows.append(summarize(path, expected) if path.is_file() else
                    dict(run=name, passed=False, error='missing verdict'))
    print(json.dumps(dict(thresholds_sha256=expected, runs=rows), indent=2,allow_nan=False))
    return int(not all(row['passed'] for row in rows))


if __name__ == '__main__':
    raise SystemExit(main())
