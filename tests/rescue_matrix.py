"""Serial, loopback-only Gazebo rescue trials and independent post-flight checks."""
import argparse
import json
import math
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
ARENAS=ROOT/'evidence/arenas/rescue-v3'


def read(path):
    return json.loads(path.read_text()) if path.exists() else {}


def progress(path, entrance):
    """Measure physical displacement and require crossings within the opening."""
    entry_x,entry_y=entrance
    inside=returned=False
    start=None
    farthest=0.
    with path.open() as samples:
        for line in samples:
            x,y,z=json.loads(line)['xyz_m']
            if start is None:
                start=(x,y)
            farthest=max(farthest,math.dist(start,(x,y)))
            if z<=.7 or abs(y-entry_y)>=.5:
                continue
            # Crossing jitter at the door cannot establish a mission return.
            # Apply the same 8 cm tolerance used for the entry return target.
            if x>entry_x+.08:
                inside=True
            if inside and x<entry_x-.08 and math.dist(start,(x,y))<=.08:
                returned=True
    return dict(entered=inside,returned=returned,max_displacement_m=round(farthest,3))


def score(run, world, policy, operator):
    ev=ROOT/'evidence/evaluator/phase3'/run.name
    path=ev/'return.json'
    if not path.exists():
        subprocess.run([sys.executable,'tests/phase3_metrics.py','--kind','return-demo',
                        '--run',str(run),'--evaluator',str(ev),'--output',str(path),
                        '--thresholds','tests/phase3_acceptance.json'],cwd=ROOT,stdout=subprocess.DEVNULL)
    result=read(run/'result.json')
    report=read(path)
    layout=read(ARENAS/world/'evaluator-layout.json')
    telemetry=run/'flight/mavlink.jsonl'
    last=json.loads(telemetry.read_text().splitlines()[-1]) if telemetry.exists() and telemetry.stat().st_size else {}
    summary=dict(world=world,policy=policy,run=run.name,operator=operator,passed=False,
                 navigation=report.get('pass',False),errors=result.get('errors',[]),
                 failures=report.get('failed_checks',report.get('error')),final=last,
                 expected=len(layout['simulated_dummy_xy_m']))
    # Use only evaluator telemetry here, including when a mission fails.
    trajectory=ev/'trajectory.jsonl'
    if not trajectory.is_file():
        summary['trajectory_error']='no independent trajectory'
        return summary
    summary.update(progress(trajectory,layout['entry_exit_xy_m']))
    returned=summary['returned']
    if not report.get('pass'):
        return summary
    frames=report.get('camera_samples')
    if not frames or 'tags' not in frames[-1]:
        summary['failures']='missing final camera evidence'
        return summary
    tags=frames[-1]['tags']
    goals=report['goals']
    offset=goals['initial_world_from_map_translation_m']
    angle=goals['initial_world_from_map_yaw_rad']
    c,s=math.cos(angle),math.sin(angle)
    def cell(x,y):
        dx,dy=x-offset[0],y-offset[1]
        return [math.floor(c*dx+s*dy),math.floor(c*dy-s*dx)]
    expected=sorted(cell(*xy) for xy in layout['simulated_dummy_xy_m'])
    seen=sorted(t['grid_box'] for t in tags)
    manifest=read(run/'runtime/launch.json')
    summary.update(expected_cells=expected,detected_cells=seen,returned=returned,
                   passed=bool(operator==0 and result.get('pass') and manifest.get('world_sha256')==layout['world_sha256']
                               and expected==seen and returned and result['duration_wall_s']<=1800))
    return summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--live',action='store_true')
    parser.add_argument('label')
    parser.add_argument('numbers',type=int,nargs='+',choices=range(1,16))
    parser.add_argument('--policy',choices=('frontier','v7'),help='single-policy diagnostic run')
    args=parser.parse_args()
    if not args.label.replace('-','').isalnum():parser.error('invalid label')
    output=ROOT/'evidence/evaluator/phase6'/args.label
    output.mkdir(parents=True,exist_ok=False)
    rows=[]
    for number in args.numbers:
        world=f'rescue_m{number:02d}'
        for policy in ((args.policy,) if args.policy else ('frontier','v7')):
            run=ROOT/'evidence/phase6'/f'{args.label}-{world}-{policy}'
            if run.exists() or (ROOT/'evidence/evaluator/phase3'/run.name).exists():
                raise SystemExit('Run name already in use')
            print(run.name,flush=True)
            client=subprocess.Popen([sys.executable,'tests/gcs_operator.py','start',
                                     *(['--live',world+' / '+policy] if args.live else [])],cwd=ROOT)
            try:
                code=subprocess.run([sys.executable,'run_phase3.py','--execute-sitl-navigation',
                    '--goals','tests/development/navigation/exploration_bootstrap.json',
                    '--world',world,*([] if args.live else ['--headless']),'--duration','600','--require-offline',
                    '--exploration-policy',policy,'--rescue-demo','--gcs','--output',str(run)],
                    cwd=ROOT,stdout=subprocess.DEVNULL).returncode
            finally:
                try:client.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    client.terminate()
                    client.wait(timeout=5)
            result=read(run/'result.json')
            if (code not in (0,1) or not result or result.get('operator_interrupted')
                    or result.get('operator_abort') or (args.live and client.returncode != 0)):
                raise SystemExit('Review interrupted trial before another flight')
            row=score(run,world,policy,client.returncode)
            rows.append(row)
            (output/'matrix.json').write_text(json.dumps(rows,indent=2)+'\n')
            print(row,flush=True)
    return int(not all(row['passed'] for row in rows))


if __name__=='__main__':
    raise SystemExit(main())
