#!/usr/bin/env python3
"""Read-only Phase 1 stack smoke inside an isolated loopback-only network.

Invoke through unshare as documented. Does not arm or publish aircraft controls.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists():
        parser.error('use a fresh evidence directory')
    output.mkdir(parents=True)
    addresses = json.loads(subprocess.check_output(['ip', '-j', 'address'], text=True))
    routes = subprocess.check_output(['ip', 'route', 'show', 'table', 'main'], text=True)
    if any(interface['ifname'] != 'lo' for interface in addresses) or routes.strip():
        parser.error('offline probe requires isolated namespace with only loopback and no routes')
    (output / 'network.json').write_text(json.dumps({'interfaces': addresses, 'routes': routes,
        'namespace': os.readlink('/proc/self/ns/net'), 'host_packages_changed': False}, indent=2)+'\n')
    telemetry_dir = ROOT / ".cache/qgc/sessions/Telemetry"
    initial_logs = {path: path.stat().st_mtime_ns for path in telemetry_dir.glob("*.tlog")}
    processes, handles, checks = [], [], {}
    def start(name, command, environment=None):
        handle = (output / (name+'.log')).open('w')
        handles.append(handle)
        process = subprocess.Popen(command, cwd=ROOT, env=environment, stdout=handle,
            stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name, process, command))
        return process
    def check(name, command, environment=None, timeout=30):
        with (output / (name+'.log')).open('w') as handle:
            result = subprocess.run(command, cwd=ROOT, env=environment, stdout=handle,
                stderr=subprocess.STDOUT, timeout=timeout)
        checks[name] = {'command': command, 'exit_code': result.returncode}
    result_code = 1
    try:
        launcher = start('launcher', [sys.executable, 'infra/run_sim.py', '--world', 'test_chamber',
            '--headless', '--duration', '100', '--evidence', str(output / 'runtime')])
        manifest = output / 'runtime/launch.json'
        deadline = time.monotonic()+20
        while not manifest.exists():
            if launcher.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('launcher failed before manifest')
            time.sleep(0.1)
        launch = json.loads(manifest.read_text())
        env = dict(os.environ, ROS_DOMAIN_ID='71', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
            GZ_PARTITION=launch['partition'], GZ_IP='127.0.0.1')
        agent = ROOT / '.cache/dds/agent-build/MicroXRCEAgent'
        start('dds-agent', [str(agent), 'udp4', '-p', '8888'], env)
        start('qgc', [sys.executable, 'infra/qgc_sim.py', '--duration', '85', '--log', str(output / 'qgc-runtime.log')], env)
        # Bounded settling for PX4 boot / sensor discovery; no readiness inferred here.
        time.sleep(15)
        if any(process.poll() is not None for _,process,_ in processes):
            raise RuntimeError('component exited before observation checks')
        check('sensors', [sys.executable, 'tests/run_sensor_probe.py', '--world', 'test_chamber',
            '--partition', launch['partition'], '--duration', '12', '--output', str(output / 'sensor-check')], env, 30)
        # Overlay must be sourced only in this observer process, not the Gazebo runtime.
        state_command = ['bash', '-c', 'source .cache/ros_ws/install/local_setup.bash; exec python3 interfaces/observe_px4.py --duration 8 --output "$1"',
                         'drona-observer', str(output / 'px4-state.json')]
        check('px4-state', state_command, env, 20)
        checks['components_alive'] = {'pass': all(process.poll() is None for _,process,_ in processes)}
        # QGC need not arm to verify receipt. Capture only its own open temporary
        # telemetry file; unarmed sessions may never move into the saved-log folder.
        metadata = json.loads((output / 'qgc-runtime.process.json').read_text())
        pending = [metadata['pid']]
        owned_files = []
        seen = set()
        while pending:
            pid = pending.pop()
            if pid in seen:
                continue
            seen.add(pid)
            procdir = Path('/proc') / str(pid)
            try:
                pending.extend(int(value) for value in (procdir / 'task' / str(pid) / 'children').read_text().split())
                for fd in (procdir / 'fd').iterdir():
                    try:
                        path = Path(os.readlink(fd))
                    except OSError:
                        continue
                    if path.name.startswith('FlightData') and path.suffix == '.mavlink' and path.is_file():
                        owned_files.append({'pid': pid, 'fd': str(fd), 'path': str(path)})
            except (FileNotFoundError, ProcessLookupError):
                continue
        (output / 'qgc-open-telemetry.json').write_text(json.dumps(owned_files, indent=2)+'\n')
        if owned_files:
            shutil.copyfile(owned_files[0]['path'], output / 'qgc-session.tlog')
        result_code = int(not (all(item.get('exit_code', 0) == 0 for item in checks.values()) and checks['components_alive']['pass']))
    except (RuntimeError, subprocess.TimeoutExpired, KeyboardInterrupt) as exc:
        checks['exception'] = {'error': str(exc)}
    finally:
        for _,process,_ in reversed(processes):
            if process.poll() is None:
                try:
                    os.killpg(process.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        for _,process,_ in reversed(processes):
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)
        for handle in handles:
            handle.close()
        # Inspect only a new/updated QGC recording from this run, after flush/cleanup.
        recordings = [path for path in telemetry_dir.glob('*.tlog')
                      if path.stat().st_mtime_ns != initial_logs.get(path)]
        target = output / 'qgc-session.tlog'
        if recordings or target.exists():
            if recordings:
                source = max(recordings, key=lambda path: path.stat().st_mtime_ns)
                shutil.copyfile(source, target)
            check('qgc-receipt', [str(ROOT / '.cache/px4-venv/bin/python'),
                'interfaces/inspect_qgc_log.py', '--input', str(target),
                '--output', str(output / 'qgc-receipt.json')], timeout=15)
            if checks['qgc-receipt']['exit_code']:
                result_code = 1
        else:
            checks['qgc-receipt'] = {'exit_code': 1, 'error': 'No fresh QGC telemetry recording'}
            result_code = 1
        report = {'scope': 'Offline loopback-only stack observations; NO FLIGHT TEST',
            'pass': result_code == 0, 'checks': checks,
            'processes': [{'name':name, 'pid':process.pid, 'command':command, 'exit_code':process.returncode}
                          for name,process,command in processes]}
        (output / 'report.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
    return result_code


if __name__ == '__main__':
    raise SystemExit(main())
