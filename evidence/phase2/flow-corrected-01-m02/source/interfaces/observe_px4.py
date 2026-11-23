#!/usr/bin/env python3
"""Read-only PX4 DDS observation probe. No control publishers or frame conversion."""
import argparse
import json
import math
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=10)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not 0 < args.duration <= 120:
        parser.error('duration must be in (0,120]')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from px4_msgs.msg import VehicleStatus, VehicleOdometry, VehicleLocalPosition
    rclpy.init()
    node = rclpy.create_node('drona_phase1_px4_observer')
    specs = {
        'status': ('/fmu/out/vehicle_status_v1', VehicleStatus, ['arming_state', 'nav_state', 'failsafe']),
        'odometry': ('/fmu/out/vehicle_odometry', VehicleOdometry, ['pose_frame', 'position', 'velocity', 'q']),
        'local_position': ('/fmu/out/vehicle_local_position_v1', VehicleLocalPosition, ['xy_valid', 'z_valid', 'x', 'y', 'z', 'vx', 'vy', 'vz']),
    }
    data = {name: [] for name in specs}
    errors = []
    def receive(name, fields, msg):
        value = {'wall_monotonic_s': time.monotonic(), 'timestamp_us': msg.timestamp}
        for field in fields:
            val = getattr(msg, field)
            value[field] = val.tolist() if hasattr(val, 'tolist') else val
        if data[name] and value['timestamp_us'] <= data[name][-1]['timestamp_us']:
            errors.append(name + ': timestamp did not advance')
        data[name].append(value)
    subs = [node.create_subscription(typ, topic, lambda msg,n=name,f=fields: receive(n,f,msg), qos_profile_sensor_data)
            for name,(topic,typ,fields) in specs.items()]
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        for name, values in data.items():
            if len(values) < 3 or now-values[-1]['wall_monotonic_s'] > 2:
                errors.append(name + ': missing/stale/insufficient messages')
        for row in data['odometry']:
            if row['pose_frame'] == 0 or not all(math.isfinite(x) for x in row['position']+row['velocity']+row['q']):
                errors.append('invalid odometry frame or nonfinite state')
                break
        if data['local_position'] and not all(
                v['xy_valid'] and v['z_valid'] and all(math.isfinite(v[key]) for key in ('x', 'y', 'z', 'vx', 'vy', 'vz'))
                for v in data['local_position']):
            errors.append('local position invalid or nonfinite')
        report = {'pass': not errors, 'scope': 'Live PX4 DDS observations only; PX4 native NED/FRD units, no conversion or flight verdict',
                  'errors': errors, 'counts': {k:len(v) for k,v in data.items()}, 'data': data}
        def serializable(value):
            if isinstance(value, float) and not math.isfinite(value):
                return None
            if isinstance(value, list):
                return [serializable(x) for x in value]
            if isinstance(value, dict):
                return {key: serializable(val) for key, val in value.items()}
            return value
        report = serializable(report)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k != 'data'}))
        return int(bool(errors))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
