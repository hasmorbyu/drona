#!/usr/bin/env python3
"""Start the installed SLAM Toolbox with the frozen Phase2 mapping parameters."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--evidence', type=Path, required=True)
    args = parser.parse_args()
    args.evidence.mkdir(parents=True, exist_ok=True)
    config = ROOT / 'mapping/slam.yaml'
    command = ['ros2', 'launch', 'slam_toolbox', 'online_async_launch.py',
               'use_sim_time:=true', 'autostart:=true', 'slam_params_file:='+str(config)]
    with (args.evidence / 'slam.log').open('w') as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        (args.evidence / 'launch.json').write_text(json.dumps({'command': command, 'pid': process.pid,
            'parameter_sha256': hashlib.sha256(config.read_bytes()).hexdigest(),
            'scope': 'Sensor-derived SLAM only; lifecycle startup is not map acceptance'}, indent=2)+'\n')
        def stop(signum, frame):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, stop)
        try:
            return process.wait()
        except KeyboardInterrupt:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)
            return 130
        finally:
            (args.evidence / 'exit.json').write_text(json.dumps({'child_exit_code': process.returncode})+'\n')


if __name__ == '__main__':
    raise SystemExit(main())
