#!/usr/bin/env python3
"""Owned Phase 2 localisation/mapping runtime; no exploration or path planning.

Flight is an explicitly selected development test, never competition autonomy.
No Git commits, pushes or GitHub operations are performed.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time

from interfaces.phase2_bridge import WORLDS, render

ROOT = Path(__file__).resolve().parent


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')
    temporary.replace(path)


def overlay_command(command):
    overlay = ROOT / '.cache/ros_ws/install/local_setup.bash'
    return ['bash', '-c', 'source "$1"; shift; exec "$@"', 'drona-ros', str(overlay), *map(str, command)]


def latest_telemetry(path):
    """Read a bounded tail; tolerate a concurrently appended partial JSON line."""
    try:
        with path.open('rb') as source:
            source.seek(0,os.SEEK_END)
            source.seek(max(0,source.tell()-16384))
            lines=source.read().splitlines()
    except OSError:return {}
    for line in reversed(lines):
        try:return json.loads(line)
        except (ValueError,UnicodeDecodeError):continue
    return {}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', choices=WORLDS, default='test_chamber')
    parser.add_argument('--duration', type=float, default=180)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--low-texture', action='store_true', help='Development-only uniform-floor negative test')
    parser.add_argument('--execute-development-flight', action='store_true')
    parser.add_argument('--maneuvers', type=Path)
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--require-offline', action='store_true', help='Require loopback-only network namespace')
    parser.add_argument('--inject-fault', choices=['dds-stop'], help='Explicit development-only link-loss test')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not 30 <= args.duration <= 840:
        parser.error('duration must be finite and in [30,840] seconds, preserving a 60s landing margin; evaluator horizon is 600s')
    if args.inject_fault and not args.execute_development_flight:
        parser.error('fault injection requires the explicit development flight')
    if args.maneuvers and not args.execute_development_flight:
        parser.error('--maneuvers requires --execute-development-flight')
    if args.maneuvers and not args.maneuvers.is_file():
        parser.error('maneuver file does not exist')
    required = [ROOT/'infra/run_gps_denied.py', ROOT/'localization/px4_odometry.py',
                ROOT/'mapping/start_slam.py', ROOT/'mapping/monitor.py',
                ROOT/'simulation/phase2/vehicle_manifest.json',
                ROOT/'.cache/dds/agent-build/MicroXRCEAgent', ROOT/'.cache/ros_ws/install/local_setup.bash']
    if args.execute_development_flight:
        required.append(ROOT/'infra/flight_gps_denied.py')
    missing = [str(path) for path in required if not path.is_file()]
    if os.environ.get('ROS_DISTRO') != 'lyrical':
        missing.append('sourced ROS Lyrical environment')
    if missing:
        parser.error('Missing prerequisites: '+', '.join(missing))
    if args.check:
        print('Prerequisites present only; no flight, mapping or runtime verdict.')
        return 0
    output = args.output.resolve()
    if output.exists() and any(output.iterdir()):
        parser.error('use a fresh output directory; prior maps/parameters are never reused')
    evaluator_output=ROOT/'evidence/evaluator/phase2'/output.name
    if evaluator_output.exists() and any(evaluator_output.iterdir()):
        parser.error('evaluator run name already exists; choose a globally fresh output basename')
    output.mkdir(parents=True, exist_ok=True)
    source_paths=[ROOT/'run_phase2.py',ROOT/'tests/phase2_acceptance.json',
                  ROOT/'simulation/generate.py',ROOT/'simulation/phase2_scenarios.py',
                  ROOT/'simulation/config/default.json']
    for directory in ['infra','interfaces','localization','mapping']:
        source_paths.extend(path for path in (ROOT/directory).rglob('*')
                            if path.is_file() and path.suffix in ['.py','.yaml','.xml','.sh','.patch'])
    source_hashes={}
    for path in source_paths:
        destination=output/'source'/path.relative_to(ROOT)
        destination.parent.mkdir(parents=True,exist_ok=True)
        shutil.copy2(path,destination)
        source_hashes[str(path.relative_to(ROOT))]=hashlib.sha256(destination.read_bytes()).hexdigest()
    write_json(output/'source_sha256.json',source_hashes)
    if args.require_offline:
        addresses=json.loads(subprocess.check_output(['ip','-j','address'],text=True))
        routes=subprocess.check_output(['ip','route','show','table','main'],text=True)
        network={'interfaces':addresses,'routes':routes,'namespace':os.readlink('/proc/self/ns/net')}
        write_json(output/'network.json',network)
        if any(item['ifname']!='lo' for item in addresses) or routes.strip():
            parser.error('offline verification requires only loopback and no external route')
    process_records, handles = [], []
    env = dict(os.environ, ROS_DOMAIN_ID='72', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               FASTDDS_DEFAULT_PROFILES_FILE=str(ROOT/'interfaces/fastdds-local.xml'))
    started = time.monotonic()
    interrupted = False
    verdict = {'pass': False, 'scope': 'Phase 2 development localisation/mapping run', 'errors': []}
    pilot = None

    def interrupt(signum, frame):
        verdict['signal_received']={'name':signal.Signals(signum).name,'wall_monotonic_s':time.monotonic()}
        raise KeyboardInterrupt
    old_term = signal.signal(signal.SIGTERM, interrupt)
    old_int = signal.signal(signal.SIGINT, interrupt)

    def start(name, command, environment=env):
        handle = (output/(name+'.log')).open('w')
        handles.append(handle)
        process = subprocess.Popen(list(map(str,command)), cwd=ROOT, env=environment,
            stdin=subprocess.DEVNULL, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
        process_records.append({'name':name, 'pid':process.pid, 'command':list(map(str,command)), 'process':process})
        write_json(output/'processes.json', [{k:v for k,v in row.items() if k!='process'} for row in process_records])
        return process

    def stop(process, timeout=12):
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        try:
            return process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                return process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                return process.wait(timeout=3)

    try:
        launch_command = [sys.executable, 'infra/run_gps_denied.py', '--world', args.world,
            '--duration', str(args.duration+60), '--evidence', str(output/'runtime')]
        if args.headless:
            launch_command.append('--headless')
        if args.low_texture:
            launch_command.append('--low-texture')
        launcher = start('runtime', launch_command)
        manifest_path = output/'runtime/launch.json'
        while not manifest_path.exists():
            if launcher.poll() is not None or time.monotonic()-started > 25:
                raise RuntimeError('GPS-denied launcher failed before publishing launch manifest')
            time.sleep(0.1)
        manifest = json.loads(manifest_path.read_text())
        if manifest.get('ros_domain') != 72 or not manifest['partition'].startswith('drona_phase2_'):
            raise RuntimeError('Launcher manifest violates Phase 2 domain/partition contract')
        if args.maneuvers:
            manifest['development_maneuvers']=json.loads(args.maneuvers.read_text())
            write_json(output/'development-maneuvers.json',manifest['development_maneuvers'])
            manifest['development_maneuvers_sha256']=hashlib.sha256(args.maneuvers.read_bytes()).hexdigest()
            write_json(manifest_path,manifest)
        elif args.execute_development_flight:
            manifest['development_maneuvers']={'purpose':'development_mapping_test','maneuvers':[
                {'enu_offset_m':[.4,0],'yaw_offset_rad':0,'dwell_s':7},
                {'enu_offset_m':[.4,0],'yaw_offset_rad':.5,'dwell_s':5}]}
            write_json(manifest_path,manifest)
        env.update(GZ_PARTITION=manifest['partition'], GZ_IP='127.0.0.1')
        bridge_path = output/'observation-bridge.yaml'
        bridge_path.write_text(render(args.world))
        start('physics-evaluator', [sys.executable, 'tests/evaluate_physics.py', '--partition', manifest['partition'],
              '--world', args.world, '--model', 'drona_quad_0', '--duration', str(min(args.duration,600)),
              '--output', evaluator_output])
        start('dds-agent', [ROOT/'.cache/dds/agent-build/MicroXRCEAgent', 'udp4', '-p', '8888'])
        start('sensor-bridge', ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '--ros-args',
             '-p', 'config_file:='+str(bridge_path), '-p', 'use_sim_time:=true'])
        sensor_check=start('sensor-validation', [sys.executable, 'tests/sensor_health.py', '--phase2-optical-frames',
            '--duration', '12', '--output', output/'sensor-health.json'])
        start('localization', overlay_command([sys.executable, 'localization/px4_odometry.py',
             '--calibration', output/'runtime/vehicle_manifest.json', '--evidence', output/'localization']))
        start('slam', [sys.executable, 'mapping/start_slam.py', '--evidence', output/'mapping'])
        monitor = start('mapping-monitor', overlay_command([sys.executable, 'mapping/monitor.py',
             '--duration', str(args.duration), '--output', output/'mapping-observation']))
        if args.execute_development_flight:
            command = [ROOT/'.cache/px4-venv/bin/python', 'infra/flight_gps_denied.py', '--launch',
                       manifest_path, '--output', output/'flight', '--execute-sitl-flight',
                       '--mapping-health', output/'mapping-observation/status.json',
                       '--sensor-health', output/'sensor-health.json']
            if args.maneuvers:
                command += ['--maneuvers', args.maneuvers.resolve()]
            pilot = start('development-pilot', command)
        ready_seen, unhealthy_since, fault_injected = False, None, False
        while time.monotonic()-started < args.duration:
            if sensor_check.poll() not in (None,0):
                raise RuntimeError('ROS sensor validation failed; flight progression inhibited')
            for record in process_records:
                if record['name'] not in ['development-pilot', 'mapping-monitor', 'physics-evaluator', 'sensor-validation'] and not (fault_injected and record['name']=='dds-agent') and record['process'].poll() is not None:
                    raise RuntimeError(record['name']+' exited during active runtime')
            telemetry=latest_telemetry(output/'flight/mavlink.jsonl') if pilot is not None else {}
            if args.inject_fault and not fault_injected and pilot is not None and telemetry.get('phase')=='hover':
                agent_record=next(record for record in process_records if record['name']=='dds-agent')
                stop(agent_record['process'])
                fault_injected=True
                verdict['fault_injected']={'kind':args.inject_fault,'wall_elapsed_s':time.monotonic()-started,'wall_monotonic_s':time.monotonic()}
            status_path = output/'mapping-observation/status.json'
            try:
                status = json.loads(status_path.read_text())
                ready = bool(status.get('ready')) and time.time()-status_path.stat().st_mtime <= 3
            except (FileNotFoundError, json.JSONDecodeError):
                ready = False
            pilot_landing=telemetry.get('phase')=='land'
            if ready:
                ready_seen, unhealthy_since = True, None
            elif ready_seen and pilot_landing:
                verdict['localization_degraded_during_landing']=True
                # No XY progression is allowed: pilot is already in PX4 LAND
                # and must independently confirm fresh ground/disarm telemetry.
                unhealthy_since=None
            elif ready_seen:
                unhealthy_since = unhealthy_since or time.monotonic()
                if time.monotonic()-unhealthy_since > 2:
                    raise RuntimeError('Mapping/localisation became unhealthy after readiness')
            if not ready_seen and time.monotonic()-started > 90:
                raise RuntimeError('No healthy localisation/map/TF observed within bounded startup')
            if pilot is not None and pilot.poll() is not None:
                verdict['pilot_exit_code'] = pilot.returncode
                if pilot.returncode:
                    raise RuntimeError('Development flight failed; inspect preserved flight telemetry')
                # Let the mapper persist the final observations before orderly shutdown.
                time.sleep(3)
                break
            if monitor.poll() is not None:
                if monitor.returncode:
                    raise RuntimeError('Mapping monitor failed')
                break
            time.sleep(0.1)
        verdict['mapping_ready_observed'] = ready_seen
        verdict['sensor_check_exit_code'] = sensor_check.poll()
        verdict['pass'] = ready_seen and sensor_check.poll() == 0 and (pilot is None or pilot.poll() == 0)
        if not verdict['pass']:
            verdict['errors'].append('Required mapping readiness or completed flight was not observed')
    except KeyboardInterrupt:
        interrupted = True
        verdict['errors'].append('Runtime interrupted; inspect signal record and landing evidence')
    except (RuntimeError, OSError, ValueError, subprocess.TimeoutExpired) as error:
        verdict['errors'].append(str(error))
    finally:
        # Keep physics/PX4/observations alive while the owned pilot requests and verifies landing.
        if pilot is not None and pilot.poll() is None:
            verdict['pilot_cleanup_exit_code'] = stop(pilot, timeout=35)
        for record in reversed(process_records):
            if record['process'] is not pilot:
                stop(record['process'])
        for handle in handles:
            handle.close()
        verdict['duration_wall_s'] = time.monotonic()-started
        verdict['processes'] = [{**{k:v for k,v in record.items() if k!='process'},
                                'exit_code':record['process'].returncode} for record in process_records]
        verdict['operator_interrupted'] = interrupted
        write_json(output/'result.json', verdict)
        signal.signal(signal.SIGTERM, old_term)
        signal.signal(signal.SIGINT, old_int)
        print(json.dumps(verdict, indent=2))
    return 130 if interrupted else (0 if verdict['pass'] else 1)


if __name__ == '__main__':
    raise SystemExit(main())
