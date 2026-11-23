#!/usr/bin/env python3
"""Read-only Phase2 map/TF/observation monitor. No simulator or control access."""
import argparse
import json
import math
from pathlib import Path
import time

import numpy as np
from PIL import Image
import rclpy
from rclpy.clock import Clock as RclClock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from slam_toolbox.msg import LoopClosureEvent, PoseGraph
from tf2_ros import Buffer, TransformException, TransformListener


def stamp_ns(stamp):
    return stamp.sec*1_000_000_000+stamp.nanosec


class MappingMonitor(Node):
    def __init__(self, output):
        super().__init__('drona_mapping_monitor', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.output = output
        output.mkdir(parents=True, exist_ok=True)
        self.observations = (output/'observations.jsonl').open('w')
        self.last_map = self.last_scan = self.last_odom = self.last_health = None
        self.map_times = []
        self.counts = {'map': 0, 'scan': 0, 'odom': 0, 'health': 0, 'ready_checks': 0, 'checks': 0}
        self.loop_closures = 0
        self.ready_seen = False
        self.map_valid = False
        self.last_saved_odom_ns = None
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.owned_subscriptions = [self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos),
            self.create_subscription(LaserScan, '/drona/sensors/lidar', self.on_scan, qos_profile_sensor_data),
            self.create_subscription(Odometry, '/drona/odom', self.on_odom, qos_profile_sensor_data),
            self.create_subscription(DiagnosticArray, '/drona/localization/health', self.on_health, 10),
            self.create_subscription(LoopClosureEvent, '/slam_toolbox/loop_closure_event', self.on_loop_closure, 10),
            self.create_subscription(PoseGraph, '/slam_toolbox/pose_graph', self.on_graph, map_qos)]
        self.steady_clock = RclClock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1., self.write_status, clock=self.steady_clock)
        self.previous_clock_ns = None
        self.clock_reset = False

    def record(self, kind, **data):
        self.observations.write(json.dumps({'kind': kind, 'wall_monotonic_s': time.monotonic(), **data}, allow_nan=False)+'\n')
        self.observations.flush()

    def on_map(self, message):
        self.counts['map'] += 1
        now = time.monotonic()
        self.last_map = message, now
        self.map_times.append(now)
        values = np.asarray(message.data, dtype=np.int16)
        valid = (message.header.frame_id == 'map' and message.info.width > 0 and message.info.height > 0
                 and math.isfinite(message.info.resolution) and message.info.resolution > 0
                 and values.size == message.info.width*message.info.height
                 and ((values == -1) | ((values >= 0) & (values <= 100))).all())
        self.map_valid = bool(valid)
        self.record('map', stamp_ns=stamp_ns(message.header.stamp), width=message.info.width,
                    height=message.info.height, resolution=message.info.resolution, valid=bool(valid))
        if not valid:
            return
        origin = message.info.origin
        snapshot = {'frame_id': message.header.frame_id, 'stamp_ns': stamp_ns(message.header.stamp),
            'resolution': message.info.resolution, 'width': message.info.width, 'height': message.info.height,
            'origin': {'position': [origin.position.x, origin.position.y, origin.position.z],
                       'quaternion_xyzw': [origin.orientation.x, origin.orientation.y, origin.orientation.z, origin.orientation.w]},
            'data': message.data.tolist() if hasattr(message.data, 'tolist') else list(message.data),
            'source': 'Live SLAM Toolbox OccupancyGrid; no evaluator geometry'}
        temporary = self.output/'map.tmp'
        temporary.write_text(json.dumps(snapshot, allow_nan=False)+'\n')
        temporary.replace(self.output/'map.json')
        pixels = np.full(values.shape, 205, dtype=np.uint8)
        known = values >= 0
        pixels[known] = np.rint((100-values[known])*2.55).astype(np.uint8)
        raster = np.flipud(pixels.reshape(message.info.height, message.info.width))
        Image.fromarray(raster).save(self.output/'map.png')
        Image.fromarray(raster).save(self.output/'map.pgm')
        yaw = math.atan2(2*(origin.orientation.w*origin.orientation.z+origin.orientation.x*origin.orientation.y),
                         1-2*(origin.orientation.y**2+origin.orientation.z**2))
        (self.output/'map.yaml').write_text(f'image: map.pgm\nresolution: {message.info.resolution}\n'
            f'origin: [{origin.position.x}, {origin.position.y}, {yaw}]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')

    def on_loop_closure(self, message):
        self.loop_closures += 1
        self.record('loop_closure', stamp_ns=stamp_ns(message.stamp))

    def on_graph(self, message):
        self.record('pose_graph', nodes=len(message.nodes), edges=len(message.edges),
                    connections=[[edge.source_id,edge.target_id] for edge in message.edges])

    def on_scan(self, message):
        self.last_scan = message, time.monotonic()
        self.counts['scan'] += 1

    def on_odom(self, message):
        self.last_odom = message, time.monotonic()
        self.counts['odom'] += 1
        stamp = stamp_ns(message.header.stamp)
        if self.last_saved_odom_ns is None or stamp-self.last_saved_odom_ns >= 50_000_000:
            p, q = message.pose.pose.position, message.pose.pose.orientation
            data = [p.x,p.y,p.z,q.x,q.y,q.z,q.w]
            if all(math.isfinite(value) for value in data):
                self.record('odom', stamp_ns=stamp, frame=message.header.frame_id, child=message.child_frame_id,
                            position=[p.x,p.y,p.z], quaternion_xyzw=[q.x,q.y,q.z,q.w], pose_covariance=list(message.pose.covariance))
            self.last_saved_odom_ns = stamp

    def on_health(self, message):
        self.last_health = message, time.monotonic()
        self.counts['health'] += 1

    def write_status(self):
        now = time.monotonic()
        clock = self.get_clock().now().nanoseconds
        if self.previous_clock_ns is not None and clock < self.previous_clock_ns:
            self.clock_reset = True
        self.previous_clock_ns = clock
        reasons = []
        ages = {}
        for name, state, maximum in [('scan',self.last_scan,.2),('odom',self.last_odom,.2),('map',self.last_map,2.5)]:
            age = None if state is None else (clock-stamp_ns(state[0].header.stamp))*1e-9
            ages[name+'_age_sim_s'] = age
            wall_age = None if state is None else now-state[1]
            ages[name+'_age_wall_s'] = wall_age
            wall_maximum = 2.5 if name == 'map' else 1.
            if age is None or not -.05 <= age <= maximum or wall_age > wall_maximum:
                reasons.append(name+' missing/stale/unaligned')
        if not self.map_valid:
            reasons.append('map invalid or absent')
        if self.last_scan is not None:
            scan = self.last_scan[0]
            if scan.header.frame_id != 'lidar_link' or not scan.ranges or any(math.isnan(value) for value in scan.ranges):
                reasons.append('scan frame/data invalid')
        health_ready = False
        health_message = 'No localization health received'
        if self.last_health and now-self.last_health[1] <= 1.:
            statuses = self.last_health[0].status
            if statuses:
                health_message = statuses[0].message
                values = {item.key:item.value for item in statuses[0].values}
                health_ready = (statuses[0].level[0] if isinstance(statuses[0].level, bytes) else statuses[0].level) == 0 and values.get('ready') == 'true'
        if not health_ready:
            reasons.append('localization unhealthy: '+health_message)
        tf_valid = True
        frames = {}
        for parent, child in [('odom','base_link'),('map','odom'),('base_link','lidar_link'),
                              ('base_link','camera_optical_frame'),('base_link','optical_flow_optical_frame')]:
            try:
                frame = self.buffer.lookup_transform(parent, child, Time())
                tf_stamp = stamp_ns(frame.header.stamp)
                if parent in ('odom','map'):
                    age = (clock-tf_stamp)*1e-9
                    # SLAM Toolbox deliberately future-dates map->odom by transform_timeout.
                    minimum = -.25 if parent == 'map' else -.05
                    if not minimum <= age <= .2:
                        raise ValueError('stale/unaligned transform')
                frames[parent+'->'+child] = {'stamp_ns':tf_stamp,
                    'translation':[frame.transform.translation.x,frame.transform.translation.y,frame.transform.translation.z],
                    'quaternion_xyzw':[frame.transform.rotation.x,frame.transform.rotation.y,frame.transform.rotation.z,frame.transform.rotation.w]}
            except (TransformException, ValueError) as error:
                frames[parent+'->'+child] = {'error':str(error)}
                tf_valid = False
        if not tf_valid:
            reasons.append('TF tree incomplete/stale')
        if self.clock_reset:
            reasons.append('clock reset; clean localisation/map restart required')
        ready = not reasons
        self.counts['checks'] += 1
        self.counts['ready_checks'] += int(ready)
        self.ready_seen |= ready
        map_age = ages['map_age_sim_s']
        result = {'ready':ready, 'scope':'Operational observation health only, not map accuracy or mission safety verdict',
            'clock_ns':clock, 'clock_reset':self.clock_reset, 'localization_ready':health_ready,
            'localization_message':health_message, 'map_seen':self.last_map is not None, 'map_age_sim_s':map_age,
            'scan_fresh':not any(reason.startswith('scan ') for reason in reasons), 'tf_valid':tf_valid,
            'frames':frames, 'loop_closure_events':self.loop_closures, 'counts':self.counts.copy(), 'ages':ages, 'reasons':reasons,
            'map_observed_hz_wall':(len(self.map_times)-1)/(self.map_times[-1]-self.map_times[0]) if len(self.map_times)>1 else None}
        temporary = self.output/'status.tmp'
        temporary.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
        temporary.replace(self.output/'status.json')
        self.record('status', **result)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration',type=float,default=120)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    if not 0 < args.duration <= 3600:
        parser.error('duration must be in (0,3600]')
    rclpy.init()
    monitor = MappingMonitor(args.output)
    start = time.monotonic()
    try:
        while time.monotonic()-start < args.duration:
            rclpy.spin_once(monitor,timeout_sec=.1)
    except KeyboardInterrupt:
        pass
    finally:
        result = monitor.write_status()
        result['ready_observed'] = monitor.ready_seen
        result['pass'] = monitor.counts['ready_checks'] >= 3 and monitor.counts['map'] >= 2
        (args.output/'summary.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
        monitor.observations.close()
        monitor.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return int(not result['pass'])


if __name__ == '__main__':
    raise SystemExit(main())
