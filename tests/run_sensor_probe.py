#!/usr/bin/env python3
"""Own one observation bridge and a bounded sensor health probe; no controls."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT=Path(__file__).resolve().parents[1]

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--partition',required=True)
    p.add_argument('--world',choices=['test_chamber','straight_corridor','sensor_fixture'],required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--duration',type=float,default=12)
    p.add_argument('--ros-domain',type=int,default=71)
    a=p.parse_args()
    if not 0<a.duration<=120:p.error('duration must be (0,120]')
    if not 0<=a.ros_domain<=232:p.error('ROS domain must be in [0,232]')
    out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
    config=(ROOT/'interfaces/ros_gz_bridge.yaml').read_text().replace('/world/test_chamber/',f'/world/{a.world}/')
    bridge_config=out/'observation-bridge.yaml';bridge_config.write_text(config)
    profile=ROOT/'interfaces/fastdds-local.xml'
    env={**os.environ,'GZ_PARTITION':a.partition,'GZ_IP':'127.0.0.1','ROS_DOMAIN_ID':str(a.ros_domain),
         'ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST','FASTDDS_DEFAULT_PROFILES_FILE':str(profile)}
    command=['ros2','run','ros_gz_bridge','parameter_bridge','--ros-args','-p','config_file:='+str(bridge_config),'-p','use_sim_time:=true']
    with (out/'bridge.log').open('w') as log:
        bridge=subprocess.Popen(command,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            time.sleep(1)
            probe=['python3',str(ROOT/'tests/sensor_health.py'),'--duration',str(a.duration),'--output',str(out/'health.json')]
            result=subprocess.run(probe,env=env,text=True,capture_output=True,timeout=a.duration+10)
            (out/'health.log').write_text(result.stdout+result.stderr)
            (out/'commands.json').write_text(json.dumps(dict(bridge=command,probe=probe,partition=a.partition,world=a.world,
                 qualification='STATIC SENSOR CALIBRATION ONLY' if a.world=='sensor_fixture' else 'PRODUCTION WORLD SENSOR PROBE',
                 ros_domain=a.ros_domain,profile=str(profile),probe_exit_code=result.returncode,bridge_pid=bridge.pid,
                 source_sha256={str(path.relative_to(ROOT)):hashlib.sha256(path.read_bytes()).hexdigest()
                     for path in [ROOT/'simulation/models/drona_quad/model.sdf', ROOT/'simulation/worlds'/f'{a.world}.sdf', profile]
                     if path.is_file()}),indent=2)+'\n')
            print(result.stdout);print('probe_exit',result.returncode)
        finally:
            try:os.killpg(bridge.pid,signal.SIGTERM)
            except ProcessLookupError:pass
            try:bridge.wait(timeout=3)
            except subprocess.TimeoutExpired:os.killpg(bridge.pid,signal.SIGKILL);bridge.wait(timeout=2)
            (out/'cleanup.json').write_text(json.dumps(dict(bridge_exit_code=bridge.returncode,owned_process_group=bridge.pid))+'\n')
    return result.returncode

if __name__=='__main__':raise SystemExit(main())
