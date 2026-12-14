#!/usr/bin/env python3
"""TEST/EVALUATOR ONLY: create a physical blocking wall in the M01 SITL fixture.

No vehicle connection, state substitution or flight commands. Root orchestrator
must invoke only in its explicitly selected moving-flight obstruction test.
Full geometry/request evidence must never be read by operational navigation.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time

ROOT = Path(__file__).resolve().parents[1]
MODEL_NAME = 'phase3_test_blocking_wall'
SDF = '''<sdf version="1.9"><model name="phase3_test_blocking_wall">
  <static>true</static><pose>0.72 0 1.2192 0 0 0</pose>
  <link name="wall"><collision name="physical_wall">
    <geometry><box><size>0.12 1.2 2.4384</size></box></geometry>
  </collision><visual name="visible_wall">
    <geometry><box><size>0.12 1.2 2.4384</size></box></geometry>
    <material><ambient>0.8 0.1 0.05 1</ambient><diffuse>0.8 0.1 0.05 1</diffuse></material>
  </visual></link></model></sdf>'''


def validate_launch(launch):
    if launch.get('profile') != 'gps_denied' or launch.get('ros_domain') != 72 or launch.get('world') != 'm01_straight':
        raise ValueError('obstruction fixture requires owned GPS-denied domain72 M01')
    partition = launch.get('partition')
    if not isinstance(partition, str) or not partition.startswith('drona_phase2_') or not partition.replace('_', '').isalnum():
        raise ValueError('invalid owned Gazebo partition')
    command, pid = launch['commands'][-1], launch['pids'][-1]
    pinned = ROOT/'.cache/PX4-Autopilot/build/px4_sitl_default/bin/px4'
    proc = Path('/proc')/str(pid)
    if not command or Path(command[0]).resolve() != pinned.resolve() or proc.joinpath('exe').resolve() != pinned.resolve():
        raise ValueError('not a live owned local PX4 SITL')
    actual = proc.joinpath('cmdline').read_bytes().decode().split('\0')
    if actual[:len(command)] != command:
        raise ValueError('owned SITL PID identity mismatch')
    return partition


def request_command(world='m01_straight'):
    # json.dumps is protobuf quoted-string escaping here, never shell quoting.
    request = 'sdf: '+json.dumps(SDF)+' name: '+json.dumps(MODEL_NAME)+' allow_renaming: false'
    return ['gz', 'service', '-s', '/world/'+world+'/create', '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', request]


def inject(launch_path, output):
    launch_bytes = launch_path.read_bytes();launch = json.loads(launch_bytes)
    partition = validate_launch(launch)
    output.parent.mkdir(parents=True, exist_ok=True)
    # Reserve the output before any mutation, refusing evidence reuse/races.
    with output.open('x') as reserved:
        reserved.write(json.dumps({'kind': 'blocked-route', 'request_success': False, 'status': 'STARTING'})+'\n')
    command = request_command(launch['world'])
    start = time.monotonic()
    report = {'scope': 'EVALUATOR_ONLY physical simulation obstruction; never operational input',
              'kind': 'blocked-route', 'world': launch['world'], 'partition': partition,
              'model_name': MODEL_NAME, 'sdf': SDF, 'sdf_sha256': hashlib.sha256(SDF.encode()).hexdigest(),
              'launch_sha256': hashlib.sha256(launch_bytes).hexdigest(), 'command': command,
              'wall_monotonic_s': start, 'request_success': False}
    try:
        result = subprocess.run(command, env=dict(os.environ, GZ_PARTITION=partition, GZ_IP='127.0.0.1'),
                                text=True, capture_output=True, timeout=7)
        report.update(returncode=result.returncode, stdout=result.stdout, stderr=result.stderr,
                      request_success=result.returncode == 0 and result.stdout.strip() == 'data: true')
    except (OSError, subprocess.TimeoutExpired) as error:
        report['error'] = str(error)
    report['completed_wall_monotonic_s'] = time.monotonic()
    report['request_elapsed_s'] = report['completed_wall_monotonic_s']-start
    temporary = output.with_suffix('.tmp')
    temporary.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n');temporary.replace(output)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--launch', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(argv)
    if not args.output.resolve().is_relative_to((ROOT/'evidence/evaluator').resolve()):
        parser.error('physical-obstruction geometry/request evidence must stay evaluator-only')
    if args.output.exists():parser.error('obstruction output must be fresh')
    try:
        report = inject(args.launch.resolve(), args.output.resolve())
    except (OSError, ValueError, KeyError, TypeError, IndexError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0 if report['request_success'] else 1


if __name__ == '__main__':raise SystemExit(main())
