#!/usr/bin/env python3
"""One-command Phase2 Gazebo + RViz map/SLAM-graph developer demonstration.

Starts physics headlessly and delays extra viewers until validated startup and
hover. Does not relax sensors, inject pose, edit maps or implement navigation.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from run_phase2 import latest_telemetry


def log_path(run,name):
    # Root requires an empty evidence directory at launch. Its own console log
    # must therefore live beside that directory until runtime has initialised.
    return run.parent/(run.name+'.demo-runtime.log') if name=='demo-runtime' else run/(name+'.log')


def read_json(path):
    try:return json.loads(path.read_text())
    except (OSError,ValueError):return None


def viewer_ready(run,stage):
    health=read_json(run/'sensor-health.json')
    if not health or health.get('pass') is not True:return False
    mapping=read_json(run/'mapping-observation/status.json')
    if not mapping or mapping.get('ready') is not True:return False
    if time.time()-(run/'mapping-observation/status.json').stat().st_mtime>2:return False
    if stage=='sensors':return True
    telemetry=latest_telemetry(run/'flight/mavlink.jsonl')
    return telemetry.get('phase') in ('hover','navigate') or str(telemetry.get('phase','')).startswith('maneuver_')


def stop_root(process):
    """Only ask the root to stop; never kill physics before it can land."""
    if process.poll() is not None:return process.returncode
    process.send_signal(signal.SIGINT)
    try:return process.wait(timeout=90)
    except subprocess.TimeoutExpired:
        print('Runtime cleanup still active; inspect its log. Physics was not forcibly killed.',flush=True)
        return None


def stop_observer(process):
    if process.poll() is not None:return
    try:os.killpg(process.pid,signal.SIGINT)
    except ProcessLookupError:return
    try:process.wait(timeout=5)
    except subprocess.TimeoutExpired:
        try:os.killpg(process.pid,signal.SIGTERM)
        except ProcessLookupError:pass
        try:process.wait(timeout=3)
        except subprocess.TimeoutExpired:pass


def main(navigation=False):
    p=argparse.ArgumentParser(description='Phase 3 offline navigation demo' if navigation else __doc__)
    phase='phase3' if navigation else 'phase2'
    worlds=['m01_straight','m02_l_bend','m03_t_junction']
    if not navigation:
        worlds.extend(['m06_ring','m08_symmetric'])
    p.add_argument('--world',choices=worlds,default='m02_l_bend' if navigation else 'm06_ring')
    p.add_argument('--duration',type=int,default=330)
    p.add_argument('--output',type=Path)
    p.add_argument('--view-after',choices=['hover','sensors'],default='hover')
    p.add_argument('--no-gazebo',action='store_true');p.add_argument('--no-rviz',action='store_true')
    p.add_argument('--check',action='store_true')
    a=p.parse_args()
    if not 90<=a.duration<=600:p.error('duration must be90..600 seconds')
    if os.environ.get('ROS_DISTRO')!='lyrical':p.error('source /opt/ros/lyrical/setup.zsh or setup.bash first')
    entry=ROOT/f'run_{phase}.py'
    fixture=ROOT/'tests/development'/('navigation' if navigation else '')/f'{a.world}.json'
    required=[ROOT/'mapping/phase2_demo.gui.config',ROOT/'mapping/phase2_demo.rviz',ROOT/'tests/phase2_demo_graph_check.py',entry,fixture]
    if any(not x.is_file() for x in required):p.error('demo prerequisites missing')
    if not a.no_rviz:
        import shutil
        if not shutil.which('rviz2'):p.error('RViz2 unavailable in sourced ROS environment')
    import fcntl
    with (ROOT/'.cache/phase1-launch.lock').open('a') as lock:
        try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:p.error('another simulation is running; stop its ROOT terminal with Ctrl+C first')
    if a.check:
        print('Demo prerequisites available; no simulation or flight test performed.');return 0
    parent=ROOT/'evidence'/phase;parent.mkdir(parents=True,exist_ok=True)
    run=Path(tempfile.mkdtemp(prefix='demo-graph-',dir=parent)) if a.output is None else a.output.resolve()
    if a.output:
        if run.exists() and any(run.iterdir()):p.error('output must be fresh')
        run.mkdir(parents=True,exist_ok=True)
    if (ROOT/'evidence/evaluator'/phase/run.name).exists():p.error('evaluator basename already exists')
    mode=(['--require-offline','--execute-sitl-navigation','--goals'] if navigation
          else ['--execute-development-flight','--maneuvers'])
    command=[sys.executable,str(entry),'--world',a.world,'--headless',
             '--duration',str(a.duration),*mode,str(fixture),'--output',str(run)]
    env=dict(os.environ,ROS_DOMAIN_ID='72',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
      FASTDDS_DEFAULT_PROFILES_FILE=str(ROOT/'interfaces/fastdds-local.xml'))
    handles=[];children=[];root=None;interrupted=False;shown=False;supervisor_error=None
    def start(name,cmd,environment=env):
        handle=log_path(run,name).open('w');handles.append(handle)
        proc=subprocess.Popen(cmd,cwd=ROOT,env=environment,stdin=subprocess.DEVNULL,
          stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
        children.append((name,proc))
        if name!='demo-runtime':
            manifest=read_json(run/'demo-viewer-processes.json') or []
            manifest.append({'name':name,'pid':proc.pid,'command':cmd})
            (run/'demo-viewer-processes.json').write_text(json.dumps(manifest,indent=2)+'\n')
        return proc
    def interrupt(signum,frame):raise KeyboardInterrupt
    prior=signal.signal(signal.SIGTERM,interrupt)
    print(f'Evidence: {run}',flush=True)
    print('Starting headless physics and strict sensor checks. Gazebo/RViz open after takeoff and hover (about50–70s).',flush=True)
    try:
        root=start('demo-runtime',command)
        graph_started=False
        while root.poll() is None:
            launch=read_json(run/'runtime/launch.json')
            if launch and not graph_started:
                start('demo-graph-observer',[sys.executable,str(ROOT/'tests/phase2_demo_graph_check.py'),'--output',str(run/'slam-graph.json')])
                graph_started=True
            if launch and not shown and viewer_ready(run,a.view_after):
                if not a.no_gazebo:
                    gui_env=dict(env,GZ_PARTITION=launch['partition'],GZ_IP='127.0.0.1',GZ_SIM_RESOURCE_PATH=str(run/'runtime/resources'))
                    start('demo-gazebo-viewer',['nice','-n','10','gz','sim','-g','--gui-config',str(ROOT/'mapping/phase2_demo.gui.config')],gui_env)
                if not a.no_rviz:
                    start('demo-rviz',['nice','-n','5','rviz2','-d',str(ROOT/'mapping/phase2_demo.rviz'),'--ros-args','-p','use_sim_time:=true'])
                shown=True
                print('LIVE: Gazebo physical flight; RViz map, LiDAR, odometry trail and SLAM pose graph. Ctrl+C here requests landing.',flush=True)
            time.sleep(.2)
    except KeyboardInterrupt:
        interrupted=True
        print('Requesting controlled landing and owned runtime cleanup…',flush=True)
        if root is not None:stop_root(root)
    except Exception as error:
        supervisor_error=str(error)
        print('Demo supervisor error: '+supervisor_error,flush=True)
        if root is not None:stop_root(root)
    finally:
        signal.signal(signal.SIGTERM,prior)
        # The graph and viewer processes have no vehicle authority.
        for name,proc in reversed(children):
            if proc is not root:stop_observer(proc)
        for h in handles:h.close()
    result=read_json(run/'result.json')
    graph=read_json(run/'slam-graph.json')
    summary={'runtime_exit_code':root.poll() if root else None,'runtime_pass':result.get('pass') if result else False,'runtime_errors':result.get('errors') if result else ['runtime result unavailable'],
      'graph_observed':bool(graph and graph.get('graph_observed')),'graph':graph,
      'viewers_opened':shown and not (a.no_gazebo and a.no_rviz),'supervisor_error':supervisor_error,'interrupted':interrupted,'run':str(run),
      'qualification':'Phase 3 development navigation. Check the independent evaluator separately.' if navigation else 'Phase2 scripted development flight with actual SLAM scan graph; no autonomous navigation claim'}
    (run/'demo-summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2),flush=True)
    return 130 if interrupted else (0 if summary['runtime_pass'] and summary['graph_observed'] and supervisor_error is None else 1)

if __name__=='__main__':raise SystemExit(main())
