"""Pair separate policy processes using fresh, matching virtual sensor layouts."""
import argparse
import json
import platform
from pathlib import Path
import resource
import subprocess
import sys
import time

import benchmark_exploration as benchmark

ROOT = Path(__file__).resolve().parents[1]


def trial(layout, policy):
    start, cpu = time.monotonic(), time.process_time()
    result = benchmark.run(layout, getattr(benchmark,policy),50)
    wall, used = time.monotonic()-start, time.process_time()-cpu
    attempts = [a for batch in result['planning_attempts'] for a in batch]
    return dict(policy=result['algorithm'],status=result['status'],goals=result['goals'],
                coverage=result['observed_free_fraction'],distance_m=result['distance_m'],
                complete=result['observed_free_fraction']==1.,wall_s=wall,cpu_s=used,
                peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                plans=len(attempts),timeouts=sum(a[1]=='TIMEOUT' for a in attempts))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',type=Path)
    p.add_argument('--worker',choices=['Frontier','V7'])
    args=p.parse_args()
    if args.worker:
        print(json.dumps(trial(json.loads(args.output.read_text()),args.worker)))
        return
    args.output.mkdir(parents=True,exist_ok=False)
    report=dict(scope='Virtual scans, coverage and host process cost only. No live rescue or hardware certification.',
                host=platform.machine(),revision=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
                max_goals=50,trials=[])
    for seed in (317,491,853):
        dest=args.output/str(seed)
        subprocess.run([sys.executable,str(ROOT/'simulation/airmouse_arenas.py'),
                        '--family','seeded','--seed',str(seed),'--output',str(dest)],
                        check=True,stdout=subprocess.DEVNULL)
        path=dest/'evaluator-layout.json'
        pair=dict(seed=seed,topology=json.loads(path.read_text())['topology_sha256'],runs=[])
        report['trials'].append(pair)
        for policy in ('Frontier','V7'):
            try:
                raw=subprocess.check_output([sys.executable,__file__,str(path),'--worker',policy],
                                            timeout=180,text=True)
                row=json.loads(raw)
            except (subprocess.SubprocessError, ValueError) as exc:
                row=dict(policy=policy,status=str(exc),complete=False)
            pair['runs'].append(row)
            print(seed,row,flush=True)
            (args.output/'summary.json').write_text(json.dumps(report,indent=2)+'\n')
    return int(not all(r['complete'] for pair in report['trials'] for r in pair['runs']))


if __name__=='__main__':
    raise SystemExit(main())
