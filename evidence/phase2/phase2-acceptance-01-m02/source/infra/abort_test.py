#!/usr/bin/env python3
"""Development SITL-only SIGINT safety regression; owns exactly one flight probe.

Waits for aircraft-estimated airborne hover, interrupts its own probe, and requires
explicit landing/disarm acknowledgement. Independent Gazebo physics is separate.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--launch', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.output.exists() and any(args.output.iterdir()):
        parser.error('abort regression output must be fresh')
    args.output.mkdir(parents=True, exist_ok=True)
    command = [sys.executable, str(ROOT / 'infra/flight_probe.py'), '--execute-sitl-flight',
               '--launch', str(args.launch), '--output', str(args.output / 'flight')]
    sent = False
    event = None
    start = time.monotonic()
    with (args.output / 'probe-output.log').open('w') as logfile:
        child = subprocess.Popen(command, stdout=logfile, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            deadline = start + 110
            while child.poll() is None and time.monotonic() < deadline:
                log = args.output / 'flight/mavlink.jsonl'
                if log.exists() and not sent:
                    rows = []
                    for line in log.read_text().splitlines():
                        try:
                            rows.append(json.loads(line))
                        except json.JSONDecodeError:
                            continue
                    positions = [r for r in rows if r.get('message', {}).get('mavpackettype') == 'LOCAL_POSITION_NED']
                    landed = [r for r in rows if r.get('message', {}).get('mavpackettype') == 'EXTENDED_SYS_STATE']
                    if positions and landed and positions[-1]['phase'] == 'hover_hold':
                        rise = positions[0]['message']['z'] - positions[-1]['message']['z']
                        if rise > .8 and landed[-1]['message']['landed_state'] == 2:
                            event = {'signal': 'SIGINT', 'child_pid': child.pid,
                                     'wall_elapsed_s': time.monotonic()-start,
                                     'estimated_rise_m': rise, 'last_phase': positions[-1]['phase']}
                            (args.output / 'hover-ready.json').write_text(json.dumps(event)+'\n')
                            # Read-only observer has a bounded opportunity to capture hover.
                            time.sleep(3)
                            os.kill(child.pid, signal.SIGINT)
                            sent = True
                time.sleep(.1)
            if child.poll() is None:
                os.kill(child.pid, signal.SIGTERM)
            code = child.wait(timeout=25)
        except KeyboardInterrupt:
            os.kill(child.pid, signal.SIGINT)
            code = child.wait(timeout=25)
        finally:
            if child.poll() is None:
                os.kill(child.pid, signal.SIGTERM)
                try:
                    child.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait(timeout=3)
    log = args.output / 'flight/mavlink.jsonl'
    results = [json.loads(x) for x in log.read_text().splitlines() if x.strip()] if log.exists() else []
    final = next((r for r in reversed(results) if 'result' in r), None)
    passed = bool(sent and code == 130 and final and final.get('result') == 'ABORT_LANDED'
                  and final.get('landing_disarm_verified') is True)
    report = {'pass': passed, 'scope': 'Controlled development probe interrupt; physics evaluation separate',
              'command': command, 'signal_event': event, 'child_exit_code': code, 'final_result': final,
              'wall_duration_s': time.monotonic()-start}
    (args.output / 'result.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
