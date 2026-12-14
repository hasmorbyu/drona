"""Serial, offline PX4/Gazebo acceptance. Run from the project root."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
CASES = {
    'junction': ('m03_t_junction', 'm03_t_junction', 'normal', None),
    'wall': ('m01_straight', 'dynamic_obstacle', 'blocked-route', 'blocked-route'),
    'bend': ('m02_l_bend', 'm02_l_bend', 'normal', None),
    'straight': ('m01_straight', 'm01_straight', 'normal', None),
    'unreachable': ('m01_straight', 'blocked', 'unreachable-goal', None),
    'odom': ('m01_straight', 'source_fault', 'odom-loss', 'odom-stop'),
    'tf': ('m01_straight', 'source_fault', 'tf-loss', 'tf-stop'),
}


def trial(name, label):
    world, goals, kind, inject = CASES[name]
    run = ROOT/'evidence/phase3'/f'{label}-{name}'
    evaluator = ROOT/'evidence/evaluator/phase3'/run.name
    if run.exists() or evaluator.exists():
        raise SystemExit(f'Refusing to reuse {run.name}')
    args = [sys.executable, 'run_phase3.py', '--execute-sitl-navigation',
            '--goals', f'tests/development/navigation/{goals}.json',
            '--world', world, '--headless', '--duration', '400',
            '--require-offline', '--output', str(run)]
    if inject:
        args.extend(['--inject-fault', inject])
    print('Starting', run.name, flush=True)
    code = subprocess.run(args, cwd=ROOT, stdout=subprocess.DEVNULL).returncode
    if code not in (0, 1) or not (run/'result.json').exists():
        raise SystemExit(f'{name} interrupted or missing runtime result ({code})')
    result = json.loads((run/'result.json').read_text())
    if result['operator_interrupted'] or any(p['exit_code'] is None for p in result['processes']):
        raise SystemExit('Review interrupted run or incomplete shutdown before continuing')
    path = evaluator/'navigation-verdict.json'
    check = subprocess.run([sys.executable, 'tests/phase3_metrics.py', '--run', str(run),
        '--evaluator', str(evaluator), '--thresholds', 'tests/phase3_acceptance.json',
        '--kind', kind, '--output', str(path)], cwd=ROOT, stdout=subprocess.DEVNULL)
    report = json.loads(path.read_text())
    passed = check.returncode == 0 and report['pass'] is True
    print(name, 'PASS' if passed else 'FAIL', report.get('failed_checks', report.get('error')),
          path, flush=True)
    return passed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('label')
    parser.add_argument('cases', nargs='+', choices=CASES)
    args = parser.parse_args()
    if not args.label.replace('-', '').isalnum() or len(set(args.cases)) != len(args.cases):
        parser.error('Use a fresh alphanumeric label with optional hyphens and unique cases')
    results = [trial(name, args.label) for name in args.cases]
    return int(not all(results))


if __name__ == '__main__':
    sys.exit(main())
