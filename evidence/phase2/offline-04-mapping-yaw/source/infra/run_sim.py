#!/usr/bin/env python3
"""Owned, bounded Phase 1 development launch; process launch is not acceptance."""
import argparse, fcntl, hashlib, json, os, signal, socket, subprocess, sys, time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--px4-root',type=Path,default=ROOT/'.cache/PX4-Autopilot')
 p.add_argument('--world',choices=['stock','test_chamber','straight_corridor'],default='test_chamber')
 p.add_argument('--headless',action='store_true');p.add_argument('--check',action='store_true')
 p.add_argument('--duration',type=float,default=60);p.add_argument('--evidence',type=Path,required=True)
 a=p.parse_args()
 stop_signal=signal.SIGINT
 def request_stop(signum,frame):
  nonlocal stop_signal
  stop_signal=signum
  raise KeyboardInterrupt
 signal.signal(signal.SIGTERM,request_stop)
 if not 0<a.duration<=600: p.error('duration must be >0 and <=600 seconds')
 a.evidence=a.evidence.resolve();a.px4_root=a.px4_root.resolve()
 if not a.check and a.evidence.exists() and any(a.evidence.iterdir()):
  print('BLOCKED: runtime evidence directory must be fresh; existing PX4 parameters/logs are preserved: '+str(a.evidence),file=sys.stderr)
  return 2
 a.evidence.mkdir(parents=True,exist_ok=True)
 (ROOT/'.cache').mkdir(exist_ok=True)
 lock=open(ROOT/'.cache/phase1-launch.lock','w');
 try: fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
 except BlockingIOError: print('BLOCKED: another DRONA launch owns lock',file=sys.stderr);return 2
 binary=a.px4_root/'build/px4_sitl_default/bin/px4'; errors=[];sockets=[]
 if os.environ.get('ROS_DISTRO')!='lyrical':errors.append('Native launcher requires sourced ROS Lyrical; do not mix runtime environments')
 if any('/opt/ros/jazzy' in os.environ.get(k,'') for k in ['LD_LIBRARY_PATH','AMENT_PREFIX_PATH','CMAKE_PREFIX_PATH']):errors.append('Jazzy paths detected in native launch environment')
 worldpath=a.px4_root/'Tools/simulation/gz/worlds/default.sdf' if a.world=='stock' else ROOT/'simulation/worlds'/f'{a.world}.sdf'
 if not worldpath.is_file():errors.append('World file absent: '+str(worldpath))
 if not binary.is_file() or not os.access(binary,os.X_OK): errors.append('PX4 executable absent: '+str(binary))
 for port in [14550,14540,8888]:
  s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
  try: s.bind(('0.0.0.0',port));sockets.append(s)
  except OSError as e: errors.append(f'UDP {port} unavailable: {e}');s.close()
 if not subprocess.run(['bash','-c','command -v gz'],capture_output=True).returncode==0:errors.append('gz executable absent')
 report=dict(status='BLOCKED' if errors else 'PREFLIGHT_ONLY',errors=errors,world=a.world,px4=str(binary),ports=[14550,14540,8888])
 (a.evidence/'preflight.json').write_text(json.dumps(report,indent=2)+'\n')
 for s in sockets:s.close()
 if errors: print('\n'.join(errors),file=sys.stderr);return 2
 if a.check:print('preflight dependencies/ports available; runtime not verified');return 0
 env=os.environ.copy();env.update(ROS_DOMAIN_ID='71',GZ_PARTITION='drona_phase1_'+str(os.getpid()),GZ_IP='127.0.0.1',PX4_GZ_STANDALONE='1',PX4_SIM_MODEL='gz_x500',PX4_SYS_AUTOSTART='4001')
 gzroot=a.px4_root/'Tools/simulation/gz';models=gzroot/'models'
 env['GZ_SIM_RESOURCE_PATH']=str(ROOT/'simulation/models')+':'+str(models)
 env['GZ_SIM_SYSTEM_PLUGIN_PATH']=str(a.px4_root/'build/px4_sitl_default/src/modules/simulation/gz_plugins')+':'+env.get('GZ_SIM_SYSTEM_PLUGIN_PATH','')
 world='default' if a.world=='stock' else a.world
 worldpath=gzroot/'worlds/default.sdf' if a.world=='stock' else ROOT/'simulation/worlds'/f'{world}.sdf'
 env['PX4_GZ_WORLD']=world
 if a.world=='stock':
  env['PX4_GZ_MODELS']=str(models)
  env['GZ_SIM_SERVER_CONFIG_PATH']=str(a.px4_root/'src/modules/simulation/gz_bridge/server.config')
 else:
  env['PX4_GZ_MODEL_NAME']='drona_quad_0'
  # Actual generic rotor geometry: FLU to PX4 FRD flips Y.
  for i,(x,y) in enumerate([(.095,.095),(-.095,-.095),(.095,-.095),(-.095,.095)]):
   env[f'PX4_PARAM_CA_ROTOR{i}_PX']=str(x);env[f'PX4_PARAM_CA_ROTOR{i}_PY']=str(y)
  # Phase1 development physics baseline: genuine simulated GNSS observations.
  # GPS-denied EKF2 flow/range fusion belongs to separately approved Phase2.
  env['PX4_PARAM_MPC_THR_HOVER']='0.5'
 seed=71 if a.world=='stock' else json.loads((ROOT/'simulation/manifest.json').read_text())['profile']['seed']
 commands=[['gz','sim','-r','-s','--seed',str(seed),'-v','4',str(worldpath)], [str(binary),'-d',str(a.px4_root/'build/px4_sitl_default/etc')]]
 if a.headless:commands[0].append('--headless-rendering')
 else:commands.insert(1,['gz','sim','-g'])
 processes=[];files=[];rc=0
 try:
  for i,cmd in enumerate(commands):
   f=open(a.evidence/f'process-{i}.log','w');files.append(f)
   proc=subprocess.Popen(cmd,env=env,cwd=a.evidence,stdout=f,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True);processes.append(proc)
  (a.evidence/'launch.json').write_text(json.dumps(dict(commands=commands,pids=[x.pid for x in processes],partition=env['GZ_PARTITION'],ros_domain=71,seed=seed,world_sha256=hashlib.sha256(worldpath.read_bytes()).hexdigest(),model_sha256=hashlib.sha256((ROOT/'simulation/models/drona_quad/model.sdf').read_bytes()).hexdigest() if a.world!='stock' else None,development_baseline='GNSS-assisted simulator physics test only; not competition or GPS-denied flight',warning='Processes started only; no integration gate passed'),indent=2)+'\n')
  print(f"Started owned processes {[x.pid for x in processes]} in {env['GZ_PARTITION']}; logs: {a.evidence}. Readiness not yet verified.",flush=True)
  deadline=time.monotonic()+a.duration
  while time.monotonic()<deadline:
   if any(x.poll() is not None for x in processes):rc=3;break
   time.sleep(.2)
 except KeyboardInterrupt:rc=128+stop_signal
 finally:
  for proc in reversed(processes):
   try:os.killpg(proc.pid,signal.SIGTERM)
   except ProcessLookupError:pass
  for proc in reversed(processes):
   try:proc.wait(timeout=8)
   except subprocess.TimeoutExpired:
    try:os.killpg(proc.pid,signal.SIGKILL)
    except ProcessLookupError:pass
    proc.wait(timeout=3)
  for f in files:f.close()
  (a.evidence/'exit.json').write_text(json.dumps(dict(exit_code=rc,process_exit_codes=[x.returncode for x in processes],runtime_acceptance='NOT_EVALUATED'))+'\n')
 return rc
if __name__=='__main__':sys.exit(main())
