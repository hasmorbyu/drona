#!/usr/bin/env python3
"""Evaluator-only Gazebo pose subscriber. No publishers, controls or ROS bridge.

Truth stays in evidence/evaluator; this tool must never supply navigation inputs.
Motion metrics are independent observations, not proof of PX4 mode/arming or safety.
"""
import argparse
import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import re
import selectors
import signal
import subprocess
import time

ROOT=Path(__file__).resolve().parents[1]


def extract(message, model):
    stamp=message.get('header',{}).get('stamp',{})
    if 'sec' not in stamp and 'nsec' not in stamp:
        raise ValueError('pose publication has no simulation timestamp')
    sim=float(stamp.get('sec',0))+float(stamp.get('nsec',0))*1e-9
    matches=[p for p in message.get('pose',[]) if p.get('name')==model]
    if len(matches)!=1:
        raise ValueError('requested model identity absent or ambiguous')
    pose=matches[0]
    xyz=[float(pose.get('position',{}).get(k,0)) for k in ['x','y','z']]
    q=[float(pose.get('orientation',{}).get(k,0)) for k in ['x','y','z','w']]
    if not all(math.isfinite(v) for v in [sim,*xyz,*q]) or abs(sum(v*v for v in q)-1)>0.01:
        raise ValueError('nonfinite pose or nonunit quaternion')
    x,y,z,w=q
    yaw=math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
    return {'sim_s':sim,'entity_id':pose.get('id'),'xyz_m':xyz,'yaw_rad':yaw}


def metrics(samples):
    if len(samples)<2:
        return {'available':False,'reason':'fewer than two model samples'}
    xyz=[s['xyz_m'] for s in samples]
    baseline=xyz[0][2]
    yaw=[samples[0]['yaw_rad']]
    for previous,current in zip(samples,samples[1:]):
        delta=math.atan2(math.sin(current['yaw_rad']-previous['yaw_rad']),math.cos(current['yaw_rad']-previous['yaw_rad']))
        yaw.append(yaw[-1]+delta)
    hover=None
    # Candidate hover is >=1.5s above baseline+0.8m with <=0.15m XYZ excursion.
    for index,start in enumerate(samples):
        if start['xyz_m'][2]<baseline+.8:continue
        window=[]
        for sample in samples[index:]:
            window.append(sample)
            if sample['sim_s']-start['sim_s']>=1.5:break
        if window[-1]['sim_s']-start['sim_s']<1.5:continue
        if max(max(s['xyz_m'][axis] for s in window)-min(s['xyz_m'][axis] for s in window) for axis in range(3))<=.15:
            hover={'start_sim_s':start['sim_s'],'end_sim_s':window[-1]['sim_s']}
            break
    displacement=max(math.hypot(p[0]-xyz[0][0],p[1]-xyz[0][1]) for p in xyz)
    return {'available':True,'sim_duration_s':samples[-1]['sim_s']-samples[0]['sim_s'],
            'baseline_model_z_m':baseline,'max_rise_m':max(p[2] for p in xyz)-baseline,
            'min_z_m':min(p[2] for p in xyz),'max_z_m':max(p[2] for p in xyz),
            'max_xy_displacement_from_first_m':displacement,
            'yaw_excursion_rad':max(yaw)-min(yaw),'final_height_above_first_m':xyz[-1][2]-baseline,
            'hover_candidate':hover,
            'limitations':'Model origin z is not ground clearance. First/final samples require flight-log context. Hover candidate is geometric only; arming/PX4 state and sequence acceptance require separate telemetry.'}


def collect(args):
    env={**os.environ,'GZ_PARTITION':args.partition,'GZ_IP':'127.0.0.1'}
    command=['gz','topic','-e','-t',f'/world/{args.world}/pose/info','--json-output','-d',str(args.duration)]
    args.output.mkdir(parents=True,exist_ok=True)
    start=time.monotonic()
    proc=subprocess.Popen(command,env=env,stdout=subprocess.PIPE,stderr=subprocess.PIPE,start_new_session=True)
    selector=selectors.DefaultSelector()
    selector.register(proc.stdout,selectors.EVENT_READ)
    selector.register(proc.stderr,selectors.EVENT_READ)
    buffer=b'';samples=[];errors=[];stderr=b'';total=0;last_sim=None;stop=False;interrupted=False
    spawn_observation = {'last_absent': None, 'first_present': None}
    def request_stop(signum,frame):
        raise KeyboardInterrupt
    previous_term=signal.signal(signal.SIGTERM,request_stop)
    try:
        with (args.output/'trajectory.jsonl').open('w') as trajectory:
            while time.monotonic()-start<args.duration and not stop:
                if proc.poll() is not None:break
                for key,_ in selector.select(timeout=.1):
                    chunk=os.read(key.fileobj.fileno(),65536)
                    if not chunk:
                        selector.unregister(key.fileobj)
                        continue
                    if key.fileobj is proc.stderr:
                        stderr=(stderr+chunk)[-16384:]
                        continue
                    total+=len(chunk)
                    buffer+=chunk
                    if len(buffer)>4*1024*1024:
                        raise ValueError('oversized/non-delimited pose publication')
                    while b'\n' in buffer:
                        line,buffer=buffer.split(b'\n',1)
                        if not line.strip():continue
                        try:
                            message=json.loads(line)
                            if args.watch_spawn and spawn_observation['first_present'] is None:
                                header = message.get('header', {}).get('stamp', {})
                                sim_s = float(header.get('sec', 0))+float(header.get('nsec', 0))*1e-9
                                visible = any(p.get('name') == args.watch_spawn for p in message.get('pose', []))
                                key = 'first_present' if visible else 'last_absent'
                                spawn_observation[key] = {'sim_s': sim_s, 'receipt_wall_s': time.monotonic()}
                            sample=extract(message,args.model)
                            if last_sim is not None and sample['sim_s']<last_sim:
                                raise ValueError('simulation timestamp reset during evaluator run')
                            if last_sim is not None and sample['sim_s']-last_sim<1/args.rate:continue
                            last_sim=sample['sim_s']
                            sample['wall_elapsed_s']=time.monotonic()-start
                            samples.append(sample)
                            trajectory.write(json.dumps(sample,allow_nan=False)+'\n')
                            if len(samples)>=6000:
                                stop=True
                                break
                        except (ValueError,KeyError,TypeError) as exc:
                            if len(errors)<20:errors.append(str(exc))
            # No messages is unavailable, never a physics pass.
    except KeyboardInterrupt:
        interrupted=True
    finally:
        selector.close()
        try:os.killpg(proc.pid,signal.SIGTERM)
        except ProcessLookupError:pass
        try:proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid,signal.SIGKILL);proc.wait(timeout=2)
        proc.stdout.close();proc.stderr.close()
        signal.signal(signal.SIGTERM,previous_term)
    worldpath=(ROOT/'evidence/arenas/rescue-v3'/args.world/f'{args.world}.sdf' if args.world.startswith('rescue_m') else ROOT/'.cache/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf'
               if args.world=='default' else (ROOT/'simulation/phase2/worlds'/f'{args.world}.sdf' if args.world.startswith('m0') else ROOT/'simulation/worlds'/f'{args.world}.sdf'))
    revision=subprocess.run(['git','rev-parse','HEAD'],cwd=ROOT,capture_output=True,text=True,timeout=5)
    report={'git_commit':revision.stdout.strip() if revision.returncode==0 else None,
            'world_source':str(worldpath),
            'world_sha256':hashlib.sha256(worldpath.read_bytes()).hexdigest() if worldpath.is_file() else None,
            'role':'EVALUATOR_ONLY; never navigation/control input','command':command,
            'partition':args.partition,'world':args.world,'model':args.model,
            'utc_finished':datetime.datetime.now(datetime.timezone.utc).isoformat(),
            'wall_duration_s':time.monotonic()-start,'subprocess_exit_code':proc.returncode,
            'json_bytes_read':total,'samples':len(samples),'errors':errors,
            'status':'INTERRUPTED' if interrupted else ('OBSERVED' if len(samples)>=2 and not errors else 'UNAVAILABLE_OR_INVALID'),
            'motion_metrics':metrics(samples),'stderr':stderr.decode(errors='replace')}
    (args.output/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    if args.watch_spawn:
        spawn_observation['entity'] = args.watch_spawn
        spawn_observation['scope'] = 'Evaluator-only first entity appearance; wall times are receipt times.'
        (args.output/'obstacle-appearance.json').write_text(json.dumps(spawn_observation, indent=2)+'\n')
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--partition',required=True)
    import sys
    sys.path.insert(0,str(ROOT))
    from interfaces.phase2_bridge import WORLDS
    p.add_argument('--world',choices=('default','straight_corridor',*WORLDS),required=True)
    p.add_argument('--model',required=True)
    p.add_argument('--watch-spawn')
    p.add_argument('--duration',type=float,default=60)
    p.add_argument('--rate',type=float,default=10)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if any(not re.fullmatch(r'[A-Za-z0-9_-]+', name)
           for name in (a.partition, a.model, a.watch_spawn) if name is not None):
        p.error('invalid partition/model name')
    if not 0<a.duration<=600 or not 0<a.rate<=10:p.error('duration (0,600], rate (0,10] required')
    output=a.output.resolve()
    if not output.is_relative_to(ROOT/'evidence/evaluator'):p.error('truth output must remain under evidence/evaluator/')
    a.output=output
    report=collect(a)
    print(json.dumps(report,indent=2,allow_nan=False))
    return 0 if report['status']=='OBSERVED' else 1


if __name__=='__main__':
    raise SystemExit(main())
