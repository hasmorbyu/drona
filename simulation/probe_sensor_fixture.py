#!/usr/bin/env python3
"""Bounded evaluator-only render calibration. STATIC aircraft, never flight.

Probes live image-derived optical flow, range response and an overview image.
Moves only static evaluator surfaces; no PX4 control or estimator receives pose.
"""
import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import statistics
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--evidence', type=Path, required=True)
p.add_argument('--px4-root', type=Path, default=ROOT/'.cache/PX4-Autopilot')
a = p.parse_args()
a.evidence = a.evidence.resolve()
a.evidence.mkdir(parents=True, exist_ok=False)
plugin_dir = a.px4_root.resolve()/'build/px4_sitl_default/src/modules/simulation/gz_plugins'
if not (plugin_dir/'libOpticalFlowSystem.so').is_file():
    p.error('Pinned, safety-patched PX4 OpticalFlowSystem plugin is required')
env = os.environ.copy()
env.update(GZ_PARTITION='drona_phase1_sensorbench_'+str(os.getpid()), GZ_IP='127.0.0.1',
           GZ_SIM_RESOURCE_PATH=str(ROOT/'simulation/models'), GZ_SIM_SYSTEM_PLUGIN_PATH=str(plugin_dir),
           GZ_DESCRIPTOR_PATH=str(a.evidence))
commands = []

def run(cmd, timeout=15):
    result = subprocess.run(cmd, env=env, capture_output=True, text=True, timeout=timeout, check=True)
    commands.append({'command': cmd, 'exit_code': result.returncode})
    return result.stdout

def sample(topic, count=1, timeout=12):
    return run(['gz', 'topic', '-e', '-t', topic, '-n', str(count), '--json-output'], timeout)

def move(name, x=0, y=0, z=0):
    command = ['gz', 'service', '-s', '/world/sensor_fixture/set_pose', '--reqtype', 'gz.msgs.Pose',
               '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req',
               f'name: "{name}" position {{x:{x} y:{y} z:{z}}}']
    response = run(command, 5)
    if 'data: true' not in response:
        raise ValueError('Gazebo did not acknowledge static calibration surface motion')

def flow_records(text):
    # The CLI emits one JSON object per message, separated by whitespace.
    decoder = json.JSONDecoder()
    values = []
    remaining = text.lstrip()
    while remaining:
        value, end = decoder.raw_decode(remaining)
        values.append(value)
        remaining = remaining[end:].lstrip()
    return values

world_path = a.evidence/'sensor-fixture.sdf'
run([sys.executable, str(ROOT/'simulation/sensor_fixture.py'), '--output', str(world_path)])
proto_dir = a.px4_root.resolve()/'src/modules/simulation/gz_msgs'
run(['protoc', '-I', str(proto_dir), '--descriptor_set_out='+str(a.evidence/'opticalflow.desc'), str(proto_dir/'opticalflow.proto')])
server_cmd = ['gz', 'sim', '-s', '-r', '--seed', '71', '--headless-rendering', '-v', '3', str(world_path)]
report = {'scope': 'STATIC evaluator-only rendered sensor calibration; NOT flight acceptance',
          'flight_acceptance': False, 'partition': env['GZ_PARTITION'], 'server_command': server_cmd}
log = (a.evidence/'server.log').open('w')
server = subprocess.Popen(server_cmd, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
flow_topic = '/world/sensor_fixture/model/drona_quad_0/link/flow_link/sensor/optical_flow/optical_flow'
range_topic = '/world/sensor_fixture/model/drona_quad_0/link/lidar_sensor_link/sensor/lidar/scan'
try:
    # A fresh live clock must arrive. This is readiness only, not sensor acceptance.
    sample('/clock', timeout=20)
    time.sleep(2)
    run([sys.executable, str(ROOT/'simulation/capture_image.py'), '--topic', '/evaluation/overview',
         '--output', str(a.evidence/'overview.png')], 15)
    run([sys.executable, str(ROOT/'simulation/capture_image.py'), '--topic',
         '/world/sensor_fixture/model/drona_quad_0/link/flow_link/sensor/flow_camera/image',
         '--output', str(a.evidence/'flow-camera.png')], 15)
    before = [json.loads(sample(range_topic)) for _ in range(3)]
    move('range_target', z=.3)
    after = [json.loads(sample(range_topic)) for _ in range(3)]
    move('range_target', x=1.5, z=.3)
    before_mean = statistics.mean(r for scan in before for r in scan['ranges'])
    after_mean = statistics.mean(r for scan in after for r in scan['ranges'])
    range_change = before_mean-after_mean
    report['range'] = {'before_m': before_mean, 'after_m': after_mean, 'expected_change_m': .325,
                       'measured_change_m': range_change, 'pass': abs(range_change-.325)<.05,
                       'before': before, 'after': after}
    stationary = flow_records(sample(flow_topic, count=20))
    raw_path = a.evidence/'flow-moving.jsonl'
    with raw_path.open('w') as out:
        collector = subprocess.Popen(['gz', 'topic', '-e', '-t', flow_topic, '-n', '100', '--json-output'],
                                     env=env, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            for i in range(30):
                move('floor_texture', x=.01*(i+1))
                time.sleep(.03)
            collector.wait(timeout=7)
        finally:
            if collector.poll() is None:
                os.killpg(collector.pid, signal.SIGTERM)
                collector.wait(timeout=3)
    moving = flow_records(raw_path.read_text())
    # Remove physical visual texture from FOV: true negative feature condition.
    move('floor_texture', x=20)
    time.sleep(.5)
    featureless = flow_records(sample(flow_topic, count=25))
    move('floor_texture')
    positive = [x for x in moving if x.get('quality', 0)>0 and
                math.hypot(x.get('integratedX', 0), x.get('integratedY', 0))>.001]
    valid = all(0<=x.get('quality', 0)<=255 and int(x.get('integrationTimeUs', 0))>0 and
                all(math.isfinite(x.get(k, 0)) for k in ('integratedX','integratedY'))
                for x in stationary+moving+featureless)
    report['flow'] = {'stationary': stationary, 'featureless': featureless,
                      'moving_samples': len(moving), 'positive_motion_samples': len(positive),
                      'quality_range': [min(x.get('quality',0) for x in moving), max(x.get('quality',0) for x in moving)],
                      'positive_samples': positive, 'valid_records': valid,
                      'pass': valid and len(positive)>=5 and all(x.get('quality',0)==0 for x in featureless)}
    report['pass'] = report['range']['pass'] and report['flow']['pass']
except Exception as exc:
    report.update({'pass': False, 'error': str(exc)})
finally:
    try:
        os.killpg(server.pid, signal.SIGINT)
        server.wait(timeout=8)
    except (ProcessLookupError, subprocess.TimeoutExpired):
        if server.poll() is None:
            os.killpg(server.pid, signal.SIGKILL)
            server.wait(timeout=3)
    log.close()
    report['server_exit_code'] = server.returncode
    report['commands'] = commands
    (a.evidence/'result.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
print(json.dumps({k:report.get(k) for k in ('scope','pass','error','server_exit_code')}))
sys.exit(0 if report['pass'] else 1)
