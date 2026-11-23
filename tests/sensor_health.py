#!/usr/bin/env python3
"""Bounded, read-only ROS sensor health probe. Never arms or publishes controls.

A successful probe establishes message shape/freshness only, not physical sensor
fidelity, motion response, PX4 integration, QGC connection or Phase 1 acceptance.
"""
import argparse
import json
import math
from pathlib import Path
import time

TOPICS = {
    'lidar': ('/drona/sensors/lidar', 'scan', 'lidar_link'),
    'camera': ('/drona/sensors/camera', 'image', 'camera_link'),
    'camera_info': ('/drona/sensors/camera_info', 'camera_info', 'camera_link'),
    'down_range': ('/drona/sensors/down_range', 'scan', 'rangefinder_link'),
    'flow_camera': ('/drona/sensors/flow_camera', 'image', 'optical_flow_link'),
}


def validate_observation(kind, msg, frame):
    """Return sim stamp only for structurally usable observations."""
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    if not math.isfinite(stamp) or stamp < 0:
        raise ValueError('invalid timestamp')
    if msg.header.frame_id != frame:
        raise ValueError(f'frame {msg.header.frame_id!r}, expected {frame!r}')
    if kind == 'scan':
        if not (math.isfinite(msg.range_min) and math.isfinite(msg.range_max)
                and 0 <= msg.range_min < msg.range_max):
            raise ValueError('invalid sensor limits')
        angular = [msg.angle_min,msg.angle_max,msg.angle_increment,msg.time_increment,msg.scan_time]
        if not all(math.isfinite(x) for x in angular):
            raise ValueError('nonfinite scan angular/timing metadata')
        if msg.angle_max < msg.angle_min or min(msg.angle_increment,msg.time_increment,msg.scan_time) < 0:
            raise ValueError('invalid scan angular/timing metadata')
        if len(msg.ranges)>1 and msg.angle_increment <= 0:
            raise ValueError('multiple ranges require positive angular increment')
        if not msg.ranges or not any(math.isfinite(x) and msg.range_min <= x <= msg.range_max for x in msg.ranges):
            raise ValueError('no usable finite range returns')
        if any(math.isnan(x) or x == -math.inf or (math.isfinite(x) and not msg.range_min <= x <= msg.range_max) for x in msg.ranges):
            raise ValueError('invalid range samples')
    elif kind == 'image':
        bytes_per_pixel = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(msg.encoding)
        if bytes_per_pixel is None:
            raise ValueError(f'unsupported image encoding {msg.encoding!r}')
        if msg.width <= 0 or msg.height <= 0 or msg.step < msg.width * bytes_per_pixel:
            raise ValueError('invalid image dimensions/stride')
        if len(msg.data) != msg.step * msg.height:
            raise ValueError('image data size differs from stride * height')
    elif kind == 'camera_info':
        if msg.width <= 0 or msg.height <= 0 or len(msg.k) != 9:
            raise ValueError('invalid camera calibration dimensions')
        if not all(math.isfinite(x) for x in [*msg.k, *msg.d, *msg.r, *msg.p]):
            raise ValueError('nonfinite camera calibration')
        if msg.k[0] <= 0 or msg.k[4] <= 0 or msg.k[8] != 1:
            raise ValueError('invalid camera intrinsic matrix')
    else:
        raise ValueError(f'unsupported observation kind {kind}')
    return stamp


class Stream:
    def __init__(self, frame, kind):
        self.frame, self.kind = frame, kind
        self.stamps, self.received, self.errors = [], [], []

    def observe(self, msg, wall):
        try:
            stamp = validate_observation(self.kind, msg, self.frame)
            if self.stamps and stamp <= self.stamps[-1]:
                raise ValueError('timestamp stalled or reset within run')
            self.stamps.append(stamp)
            self.received.append(wall)
        except ValueError as exc:
            if len(self.errors) < 20:
                self.errors.append(str(exc))

    def summary(self, now, clock, max_age, minimum):
        age = now - self.received[-1] if self.received else None
        sim_age = clock - self.stamps[-1] if clock is not None and self.stamps else None
        wall_gap = max((b-a for a,b in zip(self.received,self.received[1:])),default=0)
        sim_gap = max((b-a for a,b in zip(self.stamps,self.stamps[1:])),default=0)
        good = (wall_gap <= max_age and sim_gap <= max_age and len(self.stamps) >= minimum and not self.errors and age is not None
                and age <= max_age and sim_age is not None and -0.05 <= sim_age <= max_age)
        duration = self.stamps[-1] - self.stamps[0] if len(self.stamps) > 1 else 0
        return {'pass': good, 'valid_messages': len(self.stamps), 'errors': self.errors,
                'last_wall_age_s': age, 'last_sim_age_s': sim_age,
                'max_observed_wall_gap_s':wall_gap,'max_observed_sim_gap_s':sim_gap,
                'sim_duration_s': duration,
                'observed_hz_sim': (len(self.stamps)-1)/duration if duration else None,
                'expected_frame': self.frame, 'kind': self.kind}


def run(args):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import CameraInfo, Image, LaserScan
    rclpy.init()
    node = rclpy.create_node('drona_phase1_sensor_acceptance')
    topics = dict(TOPICS)
    if getattr(args,'phase2_optical_frames',False):
        topics.update(camera=('/drona/sensors/camera','image','camera_optical_frame'),
                      camera_info=('/drona/sensors/camera_info','camera_info','camera_optical_frame'),
                      flow_camera=('/drona/sensors/flow_camera','image','optical_flow_optical_frame'))
    streams = {name: Stream(topics[name][2], topics[name][1]) for name in args.sensors}
    clock_state = {'value': None, 'wall': None, 'previous': None, 'errors': []}
    def on_clock(msg):
        value = msg.clock.sec + msg.clock.nanosec * 1e-9
        old = clock_state['value']
        if old is not None and value < old:
            clock_state['errors'].append('clock reset within run')
        clock_state.update(value=value, wall=time.monotonic())
    subscriptions = [node.create_subscription(Clock, '/clock', on_clock, qos_profile_sensor_data)]
    for name, stream in streams.items():
        typ = {'scan': LaserScan, 'image': Image, 'camera_info': CameraInfo}[stream.kind]
        subscriptions.append(node.create_subscription(typ, topics[name][0],
            lambda msg, s=stream: s.observe(msg, time.monotonic()), qos_profile_sensor_data))
    start = time.monotonic()
    try:
        while time.monotonic()-start < args.duration:
            rclpy.spin_once(node, timeout_sec=min(0.1, args.duration))
        now = time.monotonic()
        results = {name: stream.summary(now, clock_state['value'], args.max_age, args.minimum) for name, stream in streams.items()}
        clock_ok = (clock_state['wall'] is not None and now-clock_state['wall'] <= args.max_age
                    and not clock_state['errors'])
        return {'scope': 'ROS sensor structure and freshness only; optical flow measurement NOT tested',
                'pass': clock_ok and all(x['pass'] for x in results.values()),
                'duration_wall_s': now-start, 'clock_fresh': clock_ok,
                'clock_errors': clock_state['errors'], 'streams': results}
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=8)
    parser.add_argument('--max-age', type=float, default=1)
    parser.add_argument('--minimum', type=int, default=3)
    parser.add_argument('--sensors', nargs='+', choices=TOPICS, default=list(TOPICS))
    parser.add_argument('--output', type=Path)
    parser.add_argument('--phase2-optical-frames', action='store_true', help='Explicit Phase2 calibrated ROS optical headers')
    args = parser.parse_args()
    if not 0 < args.duration <= 120 or not 0 < args.max_age <= 10 or args.minimum < 2:
        parser.error('duration must be (0,120], max age (0,10], minimum >=2')
    try:
        result = run(args)
        code = 0 if result['pass'] else 1
    except (ImportError, RuntimeError) as exc:
        result = {'pass': False, 'status': 'BLOCKED', 'error': str(exc)}
        code = 2
    text = json.dumps(result, indent=2, allow_nan=False) + '\n'
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text)
    print(text, end='')
    return code


if __name__ == '__main__':
    raise SystemExit(main())
