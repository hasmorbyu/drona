#!/usr/bin/env python3
"""Bounded stock QGC telemetry viewer with separate simulator-only settings."""
import argparse
import configparser
import json
import os
from pathlib import Path
import signal
import socket
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=90)
    parser.add_argument('--log', type=Path, required=True)
    args = parser.parse_args()
    if not 0 < args.duration <= 600:
        parser.error('duration must be in (0,600]')
    executable = ROOT / '.cache/qgc/app/AppRun'
    if not executable.exists():
        parser.error('run python3 infra/provision_qgc.py first')
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        try:
            probe.bind(('0.0.0.0', 14550))
        except OSError:
            parser.error('GCS UDP14550 already occupied')
    cache = ROOT / '.cache/qgc'
    config_path = cache / 'config/QGroundControl/QGroundControl.ini'
    config_path.parent.mkdir(parents=True, exist_ok=True)
    config = configparser.ConfigParser(interpolation=None)
    config.optionxform = str
    if config_path.exists():
        config.read(config_path)
    config['AutoConnect'] = dict(autoConnectUDP='true', autoConnectPixhawk='false', autoConnectSiKRadio='false',
        autoConnectRTKGPS='false', autoConnectLibrePilot='false', autoConnectZeroConf='false', nmeaSource='0', udpListenPort='14550')
    if not config.has_section('General'):
        config.add_section('General')
    config['General']['savePath'] = str(cache / 'sessions')
    with config_path.open('w') as target:
        config.write(target, space_around_delimiters=False)
    env = os.environ.copy()
    env.update(XDG_CONFIG_HOME=str(cache / 'config'), XDG_CACHE_HOME=str(cache / 'cache'))
    args.log.parent.mkdir(parents=True, exist_ok=True)
    with args.log.open('w') as logfile:
        process = subprocess.Popen([str(executable), '--log-output', '--logging', 'LinkManagerLog,MultiVehicleManagerLog,VehicleLog'],
            env=env, stdout=logfile, stderr=subprocess.STDOUT, start_new_session=True)
        args.log.with_suffix('.process.json').write_text(json.dumps({'pid': process.pid, 'command': str(executable), 'config': str(config_path)}, indent=2)+'\n')
        try:
            return process.wait(timeout=args.duration)
        except (subprocess.TimeoutExpired, KeyboardInterrupt):
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)
            return 0


if __name__ == '__main__':
    raise SystemExit(main())
