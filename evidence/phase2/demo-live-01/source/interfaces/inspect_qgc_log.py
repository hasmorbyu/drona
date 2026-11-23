#!/usr/bin/env python3
"""Read an actual QGC telemetry recording; never connect to a live control link."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from pymavlink import mavutil


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.input = args.input.resolve()
    if not args.input.is_file():
        parser.error('input must be an existing local telemetry file')
    counts, heartbeats = Counter(), []
    connection = mavutil.mavlink_connection(str(args.input), robust_parsing=True)
    try:
        while True:
            message = connection.recv_match()
            if message is None:
                break
            if message.get_srcSystem() == 1 and message.get_srcComponent() == 1:
                counts[message.get_type()] += 1
                if message.get_type() == 'HEARTBEAT':
                    heartbeats.append(message.to_dict())
    finally:
        connection.close()
    valid_px4 = sum(message['autopilot'] == mavutil.mavlink.MAV_AUTOPILOT_PX4 for message in heartbeats)
    with args.input.open('rb') as source:
        digest = hashlib.file_digest(source, 'sha256').hexdigest()
    report = {'pass': valid_px4 >= 3 and counts['SYS_STATUS'] >= 3,
        'scope': 'Recorded QGC receipt of system1/component1 PX4 heartbeat/status; no GUI or flight verdict',
        'source': str(args.input), 'sha256': digest, 'vehicle_message_counts': dict(counts),
        'px4_heartbeat_count': valid_px4}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2))
    return int(not report['pass'])


if __name__ == '__main__':
    raise SystemExit(main())
