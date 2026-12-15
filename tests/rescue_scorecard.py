"""Read independent rescue trial results. Never provides input to a flight."""
import argparse
import hashlib
import json
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parents[1]


def reason(row):
    if row.get('passed') is True:
        return 'Passed'
    if row.get('navigation') and row.get('expected_cells') != row.get('detected_cells'):
        return f"Cells {len(row.get('detected_cells', []))}/{row['expected']}"
    why = row.get('final', {}).get('reason')
    if why:
        return why
    failures = row.get('failures')
    return (', '.join(failures) if isinstance(failures, list) else failures) or 'Review evidence'


def collect():
    folder = ROOT/'evidence/evaluator/phase6'
    rows = []
    for path in sorted(folder.glob('*/matrix.json'), key=lambda p:p.stat().st_mtime_ns):
        if not re.fullmatch(r'(?:suite(?:20f|21v)|s[0-9]+m[0-9]+[fv])',path.parent.name):
            continue
        for row in json.loads(path.read_text()):
            trial = ROOT/'evidence/phase6'/row['run']
            layout = ROOT/'evidence/arenas/rescue-v3'/row['world']/'evaluator-layout.json'
            manifest = trial/'runtime/launch.json'
            if not manifest.exists() or not layout.exists():
                continue
            if json.loads(manifest.read_text()).get('world_sha256') != json.loads(layout.read_text())['world_sha256']:
                continue
            row['sources_sha256'] = hashlib.sha256((trial/'source_sha256.json').read_bytes()).hexdigest()
            rows.append(row)
    return rows


def render(rows):
    results = []
    count = 0
    for i in range(1,16):
        cells = []
        for policy in ('frontier','v7'):
            attempts = [r for r in rows if r['world']==f'rescue_m{i:02d}' and r['policy']==policy]
            passes = [r for r in attempts if r.get('passed') is True]
            if not attempts:
                cells.append('Pending')
                continue
            count += bool(passes)
            row = (passes or attempts)[-1]
            label = row['run'].split('-')[0]
            cells.append(f"{reason(row)} (`{label}`)")
        results.append(f"| M{i:02d} | {cells[0]} | {cells[1]} |")
    return '\n'.join([
        '# Rescue flight scorecard', '',
        f'**{count}/30** map and policy combinations have at least one accepted live simulation.',
        'Results span software revisions. A pass does not establish repeatability or physical flight readiness.',
        'Each entry shows the latest pass if one exists, otherwise the latest failure.',
        'The [trial ledger](rescue-trials.json) includes failed attempts and source manifest hashes.',
        'Local flight logs are under `evidence/phase6/<run>`. Independent reports are under `evidence/evaluator/phase3/<run>/return.json`.',
        '', '| Map | Frontier | V7 |','|---|---|---|',*results,''])


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--write',action='store_true')
    args = cli.parse_args()
    rows = collect()
    if args.write:
        (ROOT/'docs/rescue-trials.json').write_text(json.dumps(rows,indent=2)+'\n')
        (ROOT/'docs/RESCUE_SCORECARD.md').write_text(render(rows))
    print(render(rows))
