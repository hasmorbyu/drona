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

from interfaces.phase2_bridge import WORLDS, RESCUE_WORLDS, render

ROOT = Path(__file__).resolve().parent


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')
    temporary.replace(path)


def overlay_command(command):
    overlay = ROOT / '.cache/ros_ws/install/local_setup.bash'
    return ['bash', '-c', 'source "$1"; shift; exec "$@"', 'drona-ros', str(overlay), *map(str, command)]


def latest_telemetry(path,event=None):
    """Read a bounded tail; tolerate a concurrently appended partial JSON line."""
    try:
        with path.open('rb') as source:
            source.seek(0,os.SEEK_END)
            source.seek(max(0,source.tell()-16384))
            lines=source.read().splitlines()
    except OSError:return {}
    for line in reversed(lines):
        try:
            value=json.loads(line)
            if event is None or value.get('event')==event:return value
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
    parser.add_argument('--navigation-goals',type=Path,help='Explicit Phase3 development navigation request; mutually exclusive with Phase2 pilot')
    parser.add_argument('--garment-fixture',action='store_true')
    parser.add_argument('--gcs',action='store_true',help='Require interactive local Start and supervise the operator link')
    parser.add_argument('--rescue-demo',action='store_true',help='Offline camera observation and return trial')
    parser.add_argument('--exploration-policy',choices=('frontier','v7'),help='Bounded simulated Phase 4 component trial')
    parser.add_argument('--check', action='store_true')
    parser.add_argument('--require-offline', action='store_true', help='Require loopback-only network namespace')
    parser.add_argument('--inject-fault', choices=['dds-stop','odom-stop','tf-stop','blocked-route'], help='Explicit development-only link-loss test')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or not 30 <= args.duration <= 840:
        parser.error('duration must be finite and in [30,840] seconds, preserving a 60s landing margin; evaluator horizon is 600s')
    if args.navigation_goals and (args.execute_development_flight or args.maneuvers):
        parser.error('Phase3 navigation and Phase2 maneuver pilots are mutually exclusive')
    if args.navigation_goals and not args.navigation_goals.is_file():
        parser.error('navigation goal file missing')
    if args.world in RESCUE_WORLDS and not (args.gcs and args.rescue_demo and args.duration >= 540):
        parser.error('rescue worlds require --gcs --rescue-demo and at least 540 s')
    if args.gcs and not args.rescue_demo:
        parser.error('GCS requires offline rescue demo')
    if args.garment_fixture and (not args.rescue_demo or args.world != 'm01_straight'):
        parser.error('garment panel is an M01 rescue demo fixture')
    if args.rescue_demo and not (args.exploration_policy and args.require_offline):
        parser.error('rescue demo requires offline exploration')
    if args.exploration_policy and (not args.navigation_goals or args.inject_fault):
        parser.error('exploration requires an isolated stationary bootstrap and no fault injection')
    if args.inject_fault in ('odom-stop','tf-stop','blocked-route') and not args.navigation_goals:
        parser.error('odom/TF fault tests are Phase3 navigation only')
    if args.inject_fault and not (args.execute_development_flight or args.navigation_goals):
        parser.error('fault injection requires the explicit development flight')
    if args.maneuvers and not args.execute_development_flight:
        parser.error('--maneuvers requires --execute-development-flight')
    if args.maneuvers and not args.maneuvers.is_file():
        parser.error('maneuver file does not exist')
    required = [ROOT/'infra/run_gps_denied.py', ROOT/'localization/px4_odometry.py',
                ROOT/'mapping/scan_filter.py', ROOT/'mapping/start_slam.py', ROOT/'mapping/monitor.py',
                ROOT/'simulation/phase2/vehicle_manifest.json',
                ROOT/'.cache/dds/agent-build/MicroXRCEAgent', ROOT/'.cache/ros_ws/install/local_setup.bash']
    if args.navigation_goals:
        required.extend([ROOT/'navigation/pilot.py',ROOT/'navigation/observe.py'])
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
    evaluator_output=ROOT/('evidence/evaluator/phase3' if args.navigation_goals else 'evidence/evaluator/phase2')/output.name
    if evaluator_output.exists() and any(evaluator_output.iterdir()):
        parser.error('evaluator run name already exists; choose a globally fresh output basename')
    output.mkdir(parents=True, exist_ok=True)
    source_paths=[ROOT/'run_phase2.py',ROOT/'tests/phase2_acceptance.json',
                  ROOT/'simulation/generate.py',ROOT/'simulation/phase2_scenarios.py',
                  ROOT/'simulation/config/default.json']
    if args.navigation_goals:
        source_paths.extend([ROOT/'run_phase3.py',ROOT/'tests/phase3_acceptance.json',
                             ROOT/'tests/phase3_metrics.py',ROOT/'tests/phase3_inject_obstacle.py',
                             ROOT/'tests/evaluate_physics.py'])
    for directory in ['infra','interfaces','localization','mapping']+(['navigation'] if args.navigation_goals else []):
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
    if args.navigation_goals:
        shutil.copy2(args.navigation_goals,output/'navigation-goals.json')
    process_records, handles = [], []
    env = dict(os.environ, ROS_DOMAIN_ID='72', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               FASTDDS_DEFAULT_PROFILES_FILE=str(ROOT/'interfaces/fastdds-local.xml'))
    if args.world in RESCUE_WORLDS:
        # The ROS observers and pilot use small matrices. A per-process
        # worker pool competes with the simulator and telemetry callbacks.
        env.update(OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1',MKL_NUM_THREADS='1')
    started = time.monotonic()
    interrupted = False
    scope = 'Phase 2 development localisation/mapping run'
    if args.navigation_goals:
        scope = 'Phase 4 exploration component trial' if args.exploration_policy else 'Phase3 development navigation run'
    verdict = {'pass': False, 'scope': scope, 'errors': []}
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
        if args.navigation_goals:
            launch_command.append('--navigation-sitl-profile')
        if args.low_texture:
            launch_command.append('--low-texture')
        if args.garment_fixture:
            launch_command.append('--garment-fixture')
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
        evaluator_command = [sys.executable, 'tests/evaluate_physics.py', '--partition', manifest['partition'],
              '--world', args.world, '--model', 'drona_quad_0', '--duration', str(min(args.duration,600)),
              '--output', evaluator_output]
        if args.inject_fault == 'blocked-route':
            evaluator_command.extend(('--watch-spawn', 'phase3_test_blocking_wall'))
        start('physics-evaluator', evaluator_command)
        start('dds-agent', [ROOT/'.cache/dds/agent-build/MicroXRCEAgent', 'udp4', '-p', '8888'])
        start('sensor-bridge', ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge', '--ros-args',
             '-p', 'config_file:='+str(bridge_path), '-p', 'use_sim_time:=true'])
        sensor_check=start('sensor-validation', [sys.executable, 'tests/sensor_health.py', '--phase2-optical-frames',
            '--duration', '12', '--output', output/'sensor-health.json'])
        localization_command = [sys.executable, 'localization/px4_odometry.py',
             '--calibration', output/'runtime/vehicle_manifest.json', '--evidence', output/'localization']
        if args.navigation_goals:
            localization_command.append('--navigation-readiness')
        start('localization', overlay_command(localization_command))
        if args.world in RESCUE_WORLDS and args.exploration_policy:
            start('scan-filter', [sys.executable, 'mapping/scan_filter.py'])
        start('slam', [sys.executable, 'mapping/start_slam.py', '--evidence', output/'mapping'] + (['--scan-turns'] if args.exploration_policy else []) + (['--narrow-arena'] if args.world in RESCUE_WORLDS else []))
        monitor = start('mapping-monitor', overlay_command([sys.executable, 'mapping/monitor.py',
             '--duration', str(args.duration), '--output', output/'mapping-observation']))
        if args.rescue_demo:
            verdict['scope']='Phase 5 offline camera and return trial'
            start('rescue-observer',overlay_command([sys.executable,'navigation/rescue_observer.py',
                  '--output',output/'rescue','--scoring-origin','0','0'] + (['--calibrated-garments'] if args.world in RESCUE_WORLDS else [])))
            start('rescue-monitor',[sys.executable,'infra/rescue_monitor.py',
                  '--navigation',output/'navigation-observation','--rescue',output/'rescue']+(['--control',output/'gcs'] if args.gcs else []))
        navigation_command = None
        if args.navigation_goals:
            start('navigation-observer',overlay_command([sys.executable,'navigation/observe.py','--output',output/'navigation-observation'] + (['--windowed'] if args.world in RESCUE_WORLDS else [])))
            navigation_command = [ROOT/'.cache/px4-venv/bin/python','navigation/pilot.py',
                '--launch',manifest_path,'--output',output/'flight','--execute-sitl-navigation',
                '--mapping-health',output/'mapping-observation/status.json','--sensor-health',output/'sensor-health.json',
                '--observations',output/'navigation-observation','--goals',output/'navigation-goals.json']
            if args.rescue_demo:
                navigation_command.append('--rescue-demo')
                if args.world in RESCUE_WORLDS:
                    navigation_command.extend(['--mission','--supervisor-pid',str(os.getpid())])
            if args.exploration_policy:
                navigation_command.extend(('--exploration-policy',args.exploration_policy))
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
            if args.gcs and (output/'gcs/abort').exists():
                verdict['operator_abort']=True
                raise KeyboardInterrupt
            if sensor_check.poll() not in (None,0):
                raise RuntimeError('ROS sensor validation failed; flight progression inhibited')
            for record in process_records:
                if record['name'] not in ['development-pilot', 'mapping-monitor', 'physics-evaluator', 'sensor-validation'] and not (fault_injected and record['name']=={'dds-stop':'dds-agent','odom-stop':'localization','tf-stop':'slam'}.get(args.inject_fault)) and record['process'].poll() is not None:
                    raise RuntimeError(record['name']+' exited during active runtime')
            telemetry=latest_telemetry(output/'flight/mavlink.jsonl') if pilot is not None else {}
            nav_command=latest_telemetry(output/'flight/mavlink.jsonl','NAV_COMMAND') if args.navigation_goals else {}
            moving=False
            if nav_command:
                try:
                    observation=json.loads((output/'navigation-observation/state.json').read_text())
                    # The physical wall trial exercises the near-waypoint
                    # braking envelope. Other loss cases retain their original
                    # moving exposure speeds.
                    commanded_speed=math.hypot(*nav_command['velocity_odom_enu_mps'])
                    measured_speed=math.hypot(*observation['odom_velocity'][:2])
                    if args.inject_fault=='blocked-route':
                        moving=.052<commanded_speed<=.060001 and .043<measured_speed<=.075
                    else:
                        moving=commanded_speed>.1 and measured_speed>.08
                except (OSError,ValueError,KeyError,TypeError):pass
            if args.inject_fault and not fault_injected and pilot is not None and ((args.navigation_goals and moving) or (not args.navigation_goals and telemetry.get('phase')=='hover')):
                fault_component={'dds-stop':'dds-agent','odom-stop':'localization','tf-stop':'slam'}.get(args.inject_fault)
                agent_record=next((record for record in process_records if record['name']==fault_component),None)
                fault_injected=True
                fault={'kind':args.inject_fault,'wall_elapsed_s':time.monotonic()-started,'wall_monotonic_s':time.monotonic()}
                if args.navigation_goals:
                    try:fault['source_sim_s']=json.loads((output/'navigation-observation/state.json').read_text())['clock_sim_s']
                    except (OSError,ValueError,KeyError):fault['source_sim_s']=None
                    write_json(output/'fault-injection.json',fault)
                verdict['fault_injected']=fault
                if args.inject_fault=='blocked-route':
                    if args.world!='m01_straight':raise RuntimeError('physical obstruction fixture is M01-only')
                    subprocess.run([sys.executable,'tests/phase3_inject_obstacle.py','--launch',manifest_path,
                        '--output',evaluator_output/'physical-obstruction.json'],env=env,check=True,timeout=8)
                else:stop(agent_record['process'])
            status_path = output/'mapping-observation/status.json'
            try:
                status = json.loads(status_path.read_text())
                ready = bool(status.get('ready')) and time.time()-status_path.stat().st_mtime <= 3
            except (FileNotFoundError, json.JSONDecodeError):
                status = None
                ready = False
            pilot_landing=telemetry.get('phase')=='land'
            permitted=True
            if args.gcs:
                control=output/'gcs'
                def fresh_file(path,seconds):
                    try:
                        # The monitor may touch the link during stat().
                        modified = path.stat().st_mtime
                        return 0 <= time.time()-modified <= seconds
                    except OSError:return False
                linked=fresh_file(control/'link',5)
                requested=(control/'start').exists()
                nav_path=output/'navigation-observation/state.json'
                try:
                    nav_ready=fresh_file(nav_path,1) and json.loads(nav_path.read_text()).get('ready') is True
                except (OSError,ValueError,AttributeError):
                    nav_ready=False
                available=(ready and linked and nav_ready and sensor_check.poll()==0
                           and fresh_file(output/'rescue/current.json',1)
                           and fresh_file(output/'rescue/camera.jpg',1))
                permitted=requested and available
                if pilot is not None and not linked:
                    raise RuntimeError('GCS link lost, requesting landing')
                if control.is_dir():
                    write_json(control/'state.json',dict(ready=available and not requested and pilot is None,
                        phase=telemetry.get('phase','STARTING' if pilot else 'READY' if available else 'INITIALIZING'),
                        policy=args.exploration_policy,elapsed=time.monotonic()-started,battery=telemetry.get('battery_percent')))
            if ready:
                ready_seen, unhealthy_since = True, None
                if navigation_command and pilot is None and permitted and sensor_check.poll() == 0:
                    # A launch manifest only proves that processes were spawned.
                    # Start the navigation pilot after actual PX4 odometry, TF,
                    # mapping and sensors are available; its watchdogs stay active.
                    verdict['navigation_pilot_started_after_readiness_s'] = time.monotonic()-started
                    pilot = start('development-pilot', navigation_command)
            elif ready_seen and pilot_landing:
                verdict['localization_degraded_during_landing']=True
                # No XY progression is allowed: pilot is already in PX4 LAND
                # and must independently confirm fresh ground/disarm telemetry.
                unhealthy_since=None
            elif ready_seen:
                unhealthy_since = unhealthy_since or time.monotonic()
                if time.monotonic()-unhealthy_since > 2:
                    verdict['mapping_unhealthy_status'] = status
                    raise RuntimeError('Mapping/localisation became unhealthy after readiness')
            if not ready_seen and time.monotonic()-started > 90:
                raise RuntimeError('No healthy localisation/map/TF observed within bounded startup')
            if navigation_command and pilot is None and time.monotonic()-started > (min(300,args.duration-90) if args.gcs else 90):
                raise RuntimeError('Phase 3 sensors/mapping were not jointly ready within bounded startup')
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
        flight_complete = (pilot is not None and pilot.poll() == 0
                           if args.navigation_goals or args.execute_development_flight else True)
        verdict['pass'] = ready_seen and sensor_check.poll() == 0 and flight_complete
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
            verdict['pilot_cleanup_exit_code'] = stop(pilot, timeout=55 if args.world in RESCUE_WORLDS else 35)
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
