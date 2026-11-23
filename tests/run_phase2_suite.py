#!/usr/bin/env python3
"""Sequential Phase2 component validation, not an exploration benchmark.

Each world starts a fresh owned runtime and map using manually authored test
instructions. The root launcher owns all simulator processes and landing. This
harness only signals its own root child; it never signals PX4 or Gazebo directly.
"""
import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import socket
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
WORLD_DURATIONS=(('m01_straight',240),('m02_l_bend',270),('m03_t_junction',300),
    ('m06_ring',330),('m08_symmetric',360))
UDP_PORTS=(14540,14550,8888)
ROOT_CLEANUP_TIMEOUT_S=240


def build_plan(prefix,root=ROOT):
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,47}',prefix):
        raise ValueError('prefix must be 1–48 ASCII letters/digits/_/-, starting with a letter or digit')
    rows=[]
    for world,duration in WORLD_DURATIONS:
        basename=prefix+'-'+world.split('_',1)[0]
        rows.append({'world':world,'duration_s':duration,'basename':basename,
            'maneuvers':root/'tests/development'/f'{world}.json',
            'run':root/'evidence/phase2'/basename,'evaluator':root/'evidence/evaluator/phase2'/basename,
            'runtime_log':root/'evidence/phase2'/(basename+'.suite-runtime.log')})
    return rows,root/'evidence/evaluator/phase2'/(prefix+'-suite.json')


def ensure_fresh(rows,aggregate):
    existing=[str(path) for row in rows for path in [row['run'],row['evaluator'],row['runtime_log']] if path.exists()]
    if aggregate.exists():existing.append(str(aggregate))
    if existing:raise ValueError('suite names must be fresh; preserving existing evidence: '+', '.join(existing))


def source_hashes(rows,root=ROOT):
    paths=[root/'run_phase2.py',root/'infra/run_gps_denied.py',root/'infra/flight_gps_denied.py',
        root/'infra/development_interlock.py',root/'localization/px4_odometry.py',root/'localization/frames.py',
        root/'localization/readiness.py',
        root/'mapping/start_slam.py',root/'mapping/monitor.py',root/'interfaces/phase2_bridge.py',
        root/'interfaces/ros_gz_bridge.yaml',root/'interfaces/fastdds-local.xml',
        root/'mapping/slam.yaml',root/'tests/phase2_acceptance.json',root/'tests/phase2_metrics.py',
        root/'tests/phase2_visuals.py',root/'simulation/phase2/models/drona_quad/model.sdf',
        root/'simulation/phase2/vehicle_manifest.json',
        root/'.cache/PX4-Autopilot/build/px4_sitl_default/bin/px4',
        root/'.cache/PX4-Autopilot/build/px4_sitl_default/src/modules/simulation/gz_plugins/libOpticalFlowSystem.so',
        root/'.cache/PX4-Autopilot/build/px4_sitl_default/OpticalFlow/install/lib/libOpticalFlow.so']
    paths += [row['maneuvers'] for row in rows]
    paths += [root/'simulation/phase2/worlds'/f"{row['world']}.sdf" for row in rows]
    paths += [root/'simulation/phase2/worlds/phase2_floor_materials/textures'/f"{row['world']}_floor.png" for row in rows]
    for row in rows:
        plan=json.loads(row['maneuvers'].read_text())
        if plan.get('purpose')!='development_mapping_test' or not isinstance(plan.get('maneuvers'),list) or not plan['maneuvers']:
            raise ValueError('not an explicit development component test plan: '+str(row['maneuvers']))
        for step in plan['maneuvers']:
            values=[*step['enu_offset_m'],step['dwell_s'],step.get('yaw_offset_rad',0)]
            if len(step['enu_offset_m'])!=2 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in values):
                raise ValueError('invalid finite development maneuver: '+str(row['maneuvers']))
    return {str(path.relative_to(root)):hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}


def proc_rows(proc_root=Path('/proc')):
    """Read process identity and group; no mutation or signals."""
    for path in proc_root.glob('[0-9]*'):
        try:
            fields=(path/'stat').read_text().rsplit(')',1)[1].split()
            if fields[0]=='Z':continue
            args=[part.decode(errors='replace') for part in (path/'cmdline').read_bytes().split(b'\0') if part]
            yield {'pid':int(path.name),'group':int(fields[2]),'arguments':args}
        except (OSError,ValueError,IndexError):continue


def simulator_process(row):
    args=row['arguments']
    if not args:return False
    name=Path(args[0]).name
    if name in ('px4','MicroXRCEAgent','async_slam_toolbox_node'):return True
    if name.startswith('gz-sim-'):return True
    return any(Path(arg).name=='gz' and following=='sim' for arg,following in zip(args,args[1:]))


def cleanup_status(run=None,root=ROOT,proc_root=Path('/proc')):
    groups=set();errors=[]
    if run is not None:
        for path in [run/'processes.json',run/'runtime/launch.json',run/'mapping/launch.json']:
            if not path.is_file():continue
            try:
                record=json.loads(path.read_text())
                if isinstance(record,list):groups.update(int(item['pid']) for item in record)
                elif 'pids' in record:groups.update(map(int,record['pids']))
                elif 'pid' in record:groups.add(int(record['pid']))
            except (ValueError,TypeError,KeyError,OSError) as error:errors.append(str(path)+': '+str(error))
    processes=list(proc_rows(proc_root))
    alive=[row for row in processes if row['group'] in groups or simulator_process(row)]
    occupied=[]
    for port in UDP_PORTS:
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as probe:
            try:probe.bind(('0.0.0.0',port))
            except OSError:occupied.append(port)
    lock_free=True
    lock_path=root/'.cache/phase1-launch.lock'
    if lock_path.exists():
        try:
            with lock_path.open('r') as lock:
                fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
                fcntl.flock(lock,fcntl.LOCK_UN)
        except OSError as error:lock_free=False;errors.append('launch lock unavailable: '+str(error))
    return {'pass':not alive and not occupied and lock_free and not errors,
        'live_processes':alive,'occupied_udp_ports':occupied,'launch_lock_free':lock_free,'errors':errors}


def root_command(row,root=ROOT):
    return [sys.executable,str(root/'run_phase2.py'),'--world',row['world'],'--duration',str(row['duration_s']),
        '--headless','--execute-development-flight','--maneuvers',str(row['maneuvers']),'--output',str(row['run'])]


def settled_cleanup(run):
    deadline=time.monotonic()+5
    while True:
        result=cleanup_status(run)
        if result['pass'] or time.monotonic()>=deadline:return result
        time.sleep(.1)


def write_report(path,report):
    temporary=path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n');temporary.replace(path)


def load_result(path):
    try:return json.loads(path.read_text())
    except (OSError,ValueError) as error:return {'pass':False,'errors':['result unavailable: '+str(error)]}


def forward_stop(state,reason,signum=None):
    """Cooperate with the owned root once; never signal a process group."""
    if state['stop_reason'] is None:state['stop_reason']=reason;state['signal']=signum
    process=state['root']
    if process is not None and process.poll() is None and not state['forwarded']:
        try:process.send_signal(signal.SIGINT)
        except ProcessLookupError:return
        state['forwarded']=True;state['cleanup_deadline']=time.monotonic()+ROOT_CLEANUP_TIMEOUT_S


def postprocess(row):
    row['evaluator'].mkdir(parents=True,exist_ok=True)
    commands={
        'accuracy':[sys.executable,str(ROOT/'tests/phase2_metrics.py'),'--run',str(row['run']),
            '--evaluator',str(row['evaluator']),'--thresholds',str(ROOT/'tests/phase2_acceptance.json'),
            '--output',str(row['evaluator']/'accuracy.json')],
        'visuals':[sys.executable,str(ROOT/'tests/phase2_visuals.py'),'--run',str(row['run']),
            '--evaluator',str(row['evaluator'])]}
    result={}
    for name,command in commands.items():
        with (row['evaluator']/(name+'.suite.log')).open('x') as log:
            try:
                completed=subprocess.run(command,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,timeout=60)
                result[name+'_exit_code']=completed.returncode
            except subprocess.TimeoutExpired:result[name+'_exit_code']='TIMEOUT_60S'
    accuracy=load_result(row['evaluator']/'accuracy.json')
    result.update(accuracy_pass=accuracy.get('pass') is True,
        failed_accuracy_checks=[key for key,value in accuracy.get('checks',{}).items() if value is not True],
        accuracy_errors=accuracy.get('errors',[]) or ([accuracy['error']] if 'error' in accuracy else []))
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--prefix',required=True,help='Globally fresh component-suite basename prefix')
    parser.add_argument('--check',action='store_true',help='Read-only prerequisite/freshness/cleanup check; no launch or evidence writes')
    args=parser.parse_args()
    try:
        rows,aggregate=build_plan(args.prefix)
        ensure_fresh(rows,aggregate)
        if os.environ.get('ROS_DISTRO')!='lyrical':raise ValueError('source /opt/ros/lyrical/setup.bash first')
        if not all(shutil.which(command) for command in ('ros2','gz')):raise ValueError('sourced ROS/Gazebo executables missing')
        hashes=source_hashes(rows)
        cleanup=cleanup_status()
        if not cleanup['pass']:raise ValueError('existing runtime/port/lock blocks sequential suite: '+json.dumps(cleanup))
    except (ValueError,OSError,TypeError,KeyError) as error:parser.error(str(error))
    if args.check:
        print(json.dumps({'status':'PREFLIGHT_ONLY','runtime_claim':False,'aggregate':str(aggregate),
            'commands':[root_command(row) for row in rows],'source_sha256':hashes,'cleanup':cleanup},indent=2))
        return 0
    aggregate.parent.mkdir(parents=True,exist_ok=True)
    # Exclusive reservation prevents a second invocation from reusing this prefix.
    with aggregate.open('x'):pass
    report={'scope':'Sequential Phase2 component validation only; manual development test maneuvers, no exploration benchmark',
        'prefix':args.prefix,'source_sha256':hashes,'runs':[],'pass':False,'status':'RUNNING'}
    write_report(aggregate,report)
    state={'root':None,'stop_reason':None,'signal':None,'forwarded':False,'cleanup_deadline':None}

    def request_stop(reason,signum=None):
        forward_stop(state,reason,signum)

    def handle_signal(signum,frame):request_stop(signal.Signals(signum).name,signum)
    previous={sig:signal.signal(sig,handle_signal) for sig in (signal.SIGINT,signal.SIGTERM)}
    try:
        for row in rows:
            if state['stop_reason']:break
            before=cleanup_status()
            if not before['pass']:
                report['stop_reason']='pre-run cleanup gate failed';report['cleanup']=before;break
            if source_hashes(rows)!=hashes:
                report['stop_reason']='suite inputs changed; no mixed-configuration continuation';break
            entry={'world':row['world'],'duration_s':row['duration_s'],'run':str(row['run']),
                'evaluator':str(row['evaluator']),'runtime_log':str(row['runtime_log']),'command':root_command(row),'pass':False}
            report['runs'].append(entry)
            row['runtime_log'].parent.mkdir(parents=True,exist_ok=True)
            print('Starting '+row['basename']+' (fresh Phase2 component run)',flush=True)
            with row['runtime_log'].open('x') as log:
                process=subprocess.Popen(entry['command'],cwd=ROOT,stdin=subprocess.DEVNULL,
                    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                state.update(root=process,forwarded=False,cleanup_deadline=None)
                entry['root_pid']=process.pid
                deadline=time.monotonic()+row['duration_s']+ROOT_CLEANUP_TIMEOUT_S
                if state['stop_reason']:request_stop(state['stop_reason'])
                while process.poll() is None:
                    now=time.monotonic()
                    if now>deadline and not state['stop_reason']:request_stop('root wall-time limit exceeded')
                    if state['cleanup_deadline'] is not None and now>state['cleanup_deadline']:
                        entry['cleanup_timeout']=True
                        entry['error']='Root did not finish bounded cooperative cleanup; left running for inspection, no further run started'
                        break
                    time.sleep(.1)
                entry['runtime_exit_code']=process.poll()
                state['root']=None
            entry['cleanup']=settled_cleanup(row['run'])
            entry['source_inputs_unchanged']=source_hashes(rows)==hashes
            if not entry['source_inputs_unchanged'] and not state['stop_reason']:
                state['stop_reason']='suite inputs changed during a run; no mixed-configuration continuation'
            runtime=load_result(row['run']/'result.json')
            entry['runtime_pass']=runtime.get('pass') is True
            entry['runtime_errors']=runtime.get('errors',[])
            if entry['runtime_exit_code']==130 and not state['stop_reason']:state['stop_reason']='owned root was interrupted'
            if state['stop_reason'] or not entry['cleanup']['pass']:
                entry['postprocessing_skipped']='suite interrupted or runtime cleanup incomplete'
                if not state['stop_reason']:state['stop_reason']='runtime cleanup gate failed'
            else:
                entry.update(postprocess(row))
                entry['pass']=bool(entry['runtime_exit_code']==0 and entry['runtime_pass']
                    and entry.get('accuracy_exit_code')==0 and entry.get('accuracy_pass')
                    and entry.get('visuals_exit_code')==0 and entry['cleanup']['pass'])
            write_report(aggregate,report)
            print(row['basename']+': '+('PASS' if entry['pass'] else 'FAIL (preserved)'),flush=True)
            if state['stop_reason']:break
        report['pass']=len(report['runs'])==len(rows) and all(row['pass'] for row in report['runs']) and not state['stop_reason']
        report['status']='PASS' if report['pass'] else ('STOPPED' if state['stop_reason'] or 'stop_reason' in report else 'FAIL')
    except (OSError,ValueError,TypeError,KeyError) as error:
        report['status']='FAIL';report['error']=str(error)
    finally:
        if state['stop_reason']:report['stop_reason']=state['stop_reason']
        if state['signal'] is not None:report['signal']=signal.Signals(state['signal']).name
        write_report(aggregate,report)
        for sig,handler in previous.items():signal.signal(sig,handler)
    print(json.dumps({'status':report['status'],'pass':report['pass'],'aggregate':str(aggregate)},indent=2))
    return 0 if report['pass'] else (130 if state['signal'] is not None else 1)


if __name__=='__main__':raise SystemExit(main())
