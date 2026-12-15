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
    parser.add_argument('--narrow-arena',action='store_true')
    parser.add_argument('--scan-turns',action='store_true')
    args = parser.parse_args()
    args.evidence.mkdir(parents=True, exist_ok=True)
    config = ROOT / 'mapping/slam.yaml'
    if args.scan_turns:
        import yaml
        params = yaml.safe_load(config.read_text())
        params['slam_toolbox']['ros__parameters']['check_min_dist_and_heading_precisely'] = True
        # Repeated real scans let the unchanged occupancy vote threshold
        # resolve sparsely sampled cells before takeoff and during holds.
        params['slam_toolbox']['ros__parameters'].update(
            minimum_travel_distance=0.0,minimum_time_interval=0.4)
        if args.narrow_arena:
            params['slam_toolbox']['ros__parameters'].update(
                resolution=.024, minimum_time_interval=.45, map_update_interval=.9,
                correlation_search_space_smear_deviation=.025,
                transform_publish_period=.01,
                correlation_search_space_dimension=.24,
                # The 11.99 m miss sentinel must be outside the hit threshold.
                max_laser_range=11.95,
                # Similar corridor scans several metres apart alias in
                # the default 8 m loop window. Keep local revisits only.
                loop_search_maximum_distance=.75,
                loop_search_space_dimension=1.2,
                loop_match_minimum_response_fine=.65,
                scan_topic='/drona/mapping/scan')
        config = args.evidence.resolve()/'scan-turns.yaml'
        config.write_text(yaml.safe_dump(params))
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
