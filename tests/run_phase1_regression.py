#!/usr/bin/env python3
"""Owned GNSS-assisted Phase1 regression after shared simulator changes.

This launches an explicitly selected simulated development flight. It is not
GPS-denied acceptance, competition autonomy, or physical-drone certification.
--check only inspects prerequisites/ports and creates no files or processes.
"""
import argparse
import bisect
import datetime
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import shutil
import signal
import socket
import subprocess
import sys
import time


ROOT = Path(__file__).resolve().parents[1]
LAUNCH_SECONDS = 210
RUN_SECONDS = 150
PILOT_LANDING_GRACE_SECONDS = 35
PROFILE = 'GNSS-assisted Phase1 simulator development regression; not GPS-denied acceptance'


def write_json(path, value):
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')
    temporary.replace(path)


def source_paths(root=ROOT):
    return [root/path for path in [
        'tests/run_phase1_regression.py', 'infra/run_sim.py', 'infra/flight_probe.py',
        'infra/flight_health.py', 'tests/evaluate_physics.py', 'tests/run_sensor_probe.py',
        'tests/sensor_health.py', 'interfaces/ros_gz_bridge.yaml', 'interfaces/fastdds-local.xml',
        'simulation/worlds/test_chamber.sdf', 'simulation/models/drona_quad/model.sdf',
        'simulation/manifest.json', '.cache/PX4-Autopilot/build/px4_sitl_default/bin/px4',
        '.cache/PX4-Autopilot/build/px4_sitl_default/OpticalFlow/install/lib/libOpticalFlow.so',
        '.cache/PX4-Autopilot/build/px4_sitl_default/src/modules/simulation/gz_plugins/libOpticalFlowSystem.so']]


def prerequisite_errors(root=ROOT):
    errors = []
    if os.environ.get('ROS_DISTRO') != 'lyrical':
        errors.append('source the native ROS Lyrical environment')
    if any('/opt/ros/jazzy' in os.environ.get(key, '')
           for key in ['LD_LIBRARY_PATH', 'AMENT_PREFIX_PATH', 'CMAKE_PREFIX_PATH']):
        errors.append('Jazzy paths are present in the native environment')
    for path in [*source_paths(root), root/'.cache/px4-venv/bin/python']:
        if not path.is_file():
            errors.append('missing prerequisite: '+str(path))
    for path in [root/'.cache/px4-venv/bin/python', root/'.cache/PX4-Autopilot/build/px4_sitl_default/bin/px4']:
        if path.exists() and not os.access(path, os.X_OK):
            errors.append('prerequisite is not executable: '+str(path))
    for command in ['gz', 'ros2']:
        if not shutil.which(command):
            errors.append('missing sourced command: '+command)
    for port in [14540, 14550, 8888]:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            try:
                probe.bind(('0.0.0.0', port))
            except OSError:
                errors.append('UDP port occupied: '+str(port))
    # Inspect the existing lock without creating or truncating it.
    launch_lock = root/'.cache/phase1-launch.lock'
    if launch_lock.exists():
        with launch_lock.open('r') as handle:
            try:
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                fcntl.flock(handle, fcntl.LOCK_UN)
            except BlockingIOError:
                errors.append('another DRONA runtime owns the launch lock')
    return errors


def ensure_fresh(output, evaluator):
    for path in [output, evaluator]:
        if path.exists():
            raise ValueError('preserving existing evidence; choose a fresh basename: '+str(path))


def stop_owned(process, grace):
    """Signal only the Popen instance we created, preserving pilot LAND first."""
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
    try:
        return process.wait(timeout=grace)
    except subprocess.TimeoutExpired:
        process.terminate()
        try:
            return process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            return process.wait(timeout=3)


def capture_child_identity(pid):
    """Capture Linux process identity before any fallback group cleanup."""
    try:
        fields = Path('/proc', str(pid), 'stat').read_text().rsplit(') ', 1)[1].split()
        return {'pid': pid, 'start_ticks': fields[19], 'pgid': os.getpgid(pid)}
    except (OSError, IndexError):
        return None


def stop_remaining_launcher_children(identities):
    """Fallback only for original, still-matching dedicated child groups."""
    results = []
    for identity in reversed(identities):
        current = capture_child_identity(identity['pid'])
        if current != identity:
            continue
        if identity['pgid'] != identity['pid']:
            results.append({'pid': identity['pid'], 'error': 'not an owned dedicated process group'})
            continue
        try:
            os.killpg(identity['pgid'], signal.SIGTERM)
            deadline = time.monotonic()+3
            while capture_child_identity(identity['pid']) == identity and time.monotonic() < deadline:
                time.sleep(.05)
            if capture_child_identity(identity['pid']) == identity:
                os.killpg(identity['pgid'], signal.SIGKILL)
            results.append({'pid': identity['pid'], 'fallback_stop_requested': True})
        except ProcessLookupError:
            pass
        except OSError as error:
            results.append({'pid': identity['pid'], 'error': str(error)})
    return results


def finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def assess_records(launch, flight, truth, physics, sensors, pilot_exit, sensor_exit):
    """Offline assessment; synthetic fixtures never qualify as runtime proof."""
    if (not all(isinstance(value, dict) for value in [launch, physics, sensors])
        or not isinstance(flight, list) or not isinstance(truth, list)
        or any(not isinstance(row, dict) for row in [*flight, *truth])):
        raise ValueError('malformed Phase1 acceptance artifacts')
    messages = lambda kind: [row for row in flight if isinstance(row.get('message'), dict)
                            and row['message'].get('mavpackettype') == kind]
    final = flight[-1] if flight else {}
    heartbeat = messages('HEARTBEAT')
    ground = messages('EXTENDED_SYS_STATE')
    completed = final.get('wall_elapsed')

    def fresh(rows):
        return bool(rows and finite(completed) and finite(rows[-1].get('wall_elapsed'))
                    and 0 <= completed-rows[-1]['wall_elapsed'] <= 1.5)

    checks = {
        'owned_gnss_phase1_profile': launch.get('ros_domain') == 71
            and launch.get('partition', '').startswith('drona_phase1_')
            and 'GNSS-assisted' in launch.get('development_baseline', ''),
        'pilot_exit_zero': pilot_exit == 0,
        'actual_completed_flight_record': final.get('result') == 'PASS_PX4_FLIGHT_SEQUENCE',
        'sensor_probe_passed': sensor_exit == 0 and sensors.get('pass') is True,
        'fresh_final_disarm': fresh(heartbeat)
            and type(heartbeat[-1]['message'].get('base_mode')) is int
            and not heartbeat[-1]['message']['base_mode'] & 128,
        'fresh_final_ground': fresh(ground) and ground[-1]['message'].get('landed_state') == 1,
        'gnss_aiding_observed': any(row['message'].get('flags', 0) & 512 for row in messages('ESTIMATOR_STATUS')),
    }
    timestamps = [row.get('sim_s') for row in truth]
    valid_truth = len(truth) >= 20 and all(finite(stamp) for stamp in timestamps)
    valid_truth = valid_truth and all(b > a for a, b in zip(timestamps, timestamps[1:]))
    valid_truth = valid_truth and all(isinstance(row.get('xyz_m'), list) and len(row['xyz_m']) == 3
        and all(finite(value) for value in row['xyz_m']) and finite(row.get('yaw_rad')) for row in truth)
    checks['evaluator_identity_and_records'] = bool(valid_truth and physics.get('status') in ('OBSERVED', 'INTERRUPTED')
        and physics.get('errors') == [] and physics.get('samples') == len(truth)
        and physics.get('partition') == launch.get('partition')
        and physics.get('world') == 'test_chamber' and physics.get('model') == 'drona_quad_0'
        and physics.get('role', '').startswith('EVALUATOR_ONLY'))
    observed = {'pilot_exit_code': pilot_exit, 'sensor_probe_exit_code': sensor_exit,
                'final_pilot_record': final, 'truth_samples': len(truth)}
    if valid_truth:
        xyz = [row['xyz_m'] for row in truth]
        unwrapped = [truth[0]['yaw_rad']]
        for a, b in zip(truth, truth[1:]):
            delta = b['yaw_rad']-a['yaw_rad']
            unwrapped.append(unwrapped[-1]+math.atan2(math.sin(delta), math.cos(delta)))
        rise = max(point[2] for point in xyz)-xyz[0][2]
        displacement = max(math.hypot(point[0]-xyz[0][0], point[1]-xyz[0][1]) for point in xyz)
        yaw_excursion = max(unwrapped)-min(unwrapped)
        final_height = xyz[-1][2]-xyz[0][2]
        positions = [row['message'] for row in flight if row.get('phase') in
            ('takeoff_hover', 'hover_hold', 'translate', 'yaw', 'land')
            and row.get('message', {}).get('mavpackettype') == 'LOCAL_POSITION_NED']
        flight_times = [row.get('time_boot_ms', -1)*.001 for row in positions]
        valid_flight_times = bool(flight_times) and all(finite(stamp) and stamp > 0 for stamp in flight_times)
        valid_flight_times = valid_flight_times and all(b > a for a, b in zip(flight_times, flight_times[1:]))
        paired = 0
        for stamp in flight_times if valid_flight_times else []:
            index = bisect.bisect_left(timestamps, stamp)
            candidates = [i for i in (index-1, index) if 0 <= i < len(timestamps)]
            paired += bool(candidates and min(abs(timestamps[i]-stamp) for i in candidates) <= .075)
        fraction = paired/len(flight_times) if flight_times else 0
        gap = max(b-a for a, b in zip(timestamps, timestamps[1:]))
        checks.update(physical_takeoff=rise >= .8, physical_translation=displacement >= .25,
            physical_yaw=yaw_excursion >= .3, physical_return_to_ground=abs(final_height) <= .15,
            complete_flight_truth_coverage=bool(valid_flight_times and gap <= .5 and fraction >= .95
                and timestamps[0] <= flight_times[0]+.075 and timestamps[-1] >= flight_times[-1]-.075))
        observed.update(max_physical_rise_m=rise, max_physical_xy_displacement_m=displacement,
            physical_yaw_excursion_rad=yaw_excursion, final_physical_height_above_initial_m=final_height,
            truth_maximum_gap_sim_s=gap, matched_flight_position_fraction=fraction,
            flight_source_start_sim_s=flight_times[0] if flight_times else None,
            flight_source_end_sim_s=flight_times[-1] if flight_times else None)
    else:
        checks['complete_flight_truth_coverage'] = False
    return {'profile': PROFILE, 'pass': all(checks.values()), 'checks': checks, 'observed': observed,
            'failed_checks': [key for key, value in checks.items() if not value]}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--check', action='store_true')
    args = parser.parse_args(argv)
    errors = prerequisite_errors()
    if args.check:
        print(json.dumps({'status': 'BLOCKED' if errors else 'PREREQUISITES_ONLY',
                          'profile': PROFILE, 'errors': errors}, indent=2))
        return 2 if errors else 0
    if not args.output:
        parser.error('--output is required for the explicit simulator regression')
    if errors:
        parser.error('; '.join(errors))
    output = args.output.resolve()
    evaluator = ROOT/'evidence/evaluator/phase2'/output.name
    try:
        ensure_fresh(output, evaluator)
    except ValueError as error:
        parser.error(str(error))
    output.mkdir(parents=True)
    handles, processes, identities = [], [], []
    pilot = launcher = sensor = None
    started = time.monotonic()
    cleaning = False
    interrupted = None
    report = {'profile': PROFILE, 'pass': False, 'errors': []}
    launch = {}

    def interrupted_by(signum, frame):
        nonlocal interrupted
        interrupted = interrupted or signal.Signals(signum).name
        if not cleaning:
            raise KeyboardInterrupt

    old_handlers = {sig: signal.signal(sig, interrupted_by) for sig in [signal.SIGINT, signal.SIGTERM]}

    def start(name, command):
        log = (output/(name+'.log')).open('w')
        handles.append(log)
        process = subprocess.Popen(list(map(str, command)), cwd=ROOT, stdin=subprocess.DEVNULL,
            stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name, process, list(map(str, command))))
        write_json(output/'processes.json', [{'name': n, 'pid': p.pid, 'command': c} for n, p, c in processes])
        return process

    try:
        paths = source_paths()
        provenance = {'profile': PROFILE, 'utc_started': datetime.datetime.now(datetime.timezone.utc).isoformat(),
            'host': platform.platform(), 'ros_distro': os.environ.get('ROS_DISTRO'),
            'source_sha256': {str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest() for path in paths}}
        version = subprocess.run(['git', '-C', str(ROOT/'.cache/PX4-Autopilot'), 'rev-parse', 'HEAD'],
                                 capture_output=True, text=True, timeout=5)
        provenance['px4_revision'] = version.stdout.strip() if version.returncode == 0 else None
        gazebo_version = subprocess.run(['gz', 'sim', '--version'], capture_output=True, text=True, timeout=5)
        provenance['gazebo_version'] = {'exit_code': gazebo_version.returncode,
            'output': (gazebo_version.stdout+gazebo_version.stderr).strip()}
        write_json(output/'provenance.json', provenance)
        launcher = start('runtime', [sys.executable, 'infra/run_sim.py', '--world', 'test_chamber',
            '--headless', '--duration', str(LAUNCH_SECONDS), '--evidence', output/'runtime'])
        manifest = output/'runtime/launch.json'
        deadline = time.monotonic()+25
        while not manifest.exists():
            if launcher.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError('Phase1 launcher failed before owned manifest')
            time.sleep(.1)
        launch = json.loads(manifest.read_text())
        if launch.get('ros_domain') != 71 or not launch.get('partition', '').startswith('drona_phase1_'):
            raise RuntimeError('launcher violated Phase1 domain/partition contract')
        identities = [identity for pid in launch['pids'] if (identity := capture_child_identity(pid)) is not None]
        start('physics-evaluator', [sys.executable, 'tests/evaluate_physics.py', '--partition', launch['partition'],
            '--world', 'test_chamber', '--model', 'drona_quad_0', '--duration', '190', '--output', evaluator])
        sensor = start('sensor-probe', [sys.executable, 'tests/run_sensor_probe.py', '--partition', launch['partition'],
            '--world', 'test_chamber', '--ros-domain', '71', '--duration', '12', '--output', output/'sensors'])
        pilot = start('development-pilot', [ROOT/'.cache/px4-venv/bin/python', 'infra/flight_probe.py',
            '--execute-sitl-flight', '--launch', manifest, '--output', output/'flight'])
        while pilot.poll() is None:
            if launcher.poll() is not None:
                raise RuntimeError('owned simulator exited during flight')
            if sensor.poll() not in (None, 0):
                raise RuntimeError('sensor validation failed; pilot landing requested')
            if time.monotonic()-started >= RUN_SECONDS:
                raise RuntimeError('bounded regression duration exceeded; pilot landing requested')
            time.sleep(.1)
        if pilot.returncode != 0:
            raise RuntimeError('Phase1 development pilot failed; preserve landing telemetry')
        # Keep the independent collector alive briefly after verified pilot exit.
        time.sleep(2)
    except KeyboardInterrupt:
        report['errors'].append('runtime interrupted; controlled pilot landing requested')
    except (OSError, RuntimeError, ValueError, KeyError, subprocess.TimeoutExpired) as error:
        report['errors'].append(str(error))
    finally:
        cleaning = True
        if pilot is not None and pilot.poll() is None:
            try:
                report['pilot_cleanup_exit_code'] = stop_owned(pilot, PILOT_LANDING_GRACE_SECONDS)
            except (OSError, subprocess.TimeoutExpired) as error:
                report['errors'].append('pilot cleanup/landing unconfirmed: '+str(error))
        for name, process, command in reversed(processes):
            if process is not pilot and process is not launcher:
                try:
                    stop_owned(process, 15)
                except (OSError, subprocess.TimeoutExpired) as error:
                    report['errors'].append(name+' cleanup failed: '+str(error))
        if launcher is not None:
            try:
                stop_owned(launcher, 25)
            except (OSError, subprocess.TimeoutExpired) as error:
                report['errors'].append('launcher cleanup failed: '+str(error))
        report['fallback_child_cleanup'] = stop_remaining_launcher_children(identities)
        if report['fallback_child_cleanup']:
            report['errors'].append('launcher required fallback child cleanup; inspect preserved process records')
        for handle in handles:
            handle.close()
        try:
            flight = [json.loads(line) for line in (output/'flight/mavlink.jsonl').read_text().splitlines() if line.strip()]
            truth = [json.loads(line) for line in (evaluator/'trajectory.jsonl').read_text().splitlines() if line.strip()]
            assessment = assess_records(launch, flight, truth,
                json.loads((evaluator/'summary.json').read_text()),
                json.loads((output/'sensors/health.json').read_text()),
                pilot.returncode if pilot else None, sensor.returncode if sensor else None)
            report['assessment'] = assessment
            report['pass'] = assessment['pass'] and not report['errors'] and not interrupted
        except (OSError, ValueError, KeyError, TypeError) as error:
            report['errors'].append('incomplete acceptance evidence: '+str(error))
        report.update(duration_wall_s=time.monotonic()-started, interrupted_by=interrupted,
            processes=[{'name': name, 'pid': process.pid, 'command': command, 'exit_code': process.returncode}
                       for name, process, command in processes])
        write_json(output/'result.json', report)
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
        print(json.dumps(report, indent=2, allow_nan=False))
    return 128+int(getattr(signal, interrupted)) if interrupted else (0 if report['pass'] else 1)


if __name__ == '__main__':
    raise SystemExit(main())
