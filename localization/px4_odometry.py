#!/usr/bin/env python3
"""Read-only PX4 estimator adapter: Odometry, TF and explicit health.

No flight commands, simulator pose subscriptions, geometry reads or map feedback.
PX4 must run with UXRCE_DDS_SYNCT=0; epoch/unaligned stamps are rejected.
"""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.clock import Clock as RclClock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import EstimatorStatusFlags, VehicleLocalPosition, VehicleOdometry
from rosgraph_msgs.msg import Clock
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

try:
    from .frames import (OPTICAL_IN_SENSOR, convert_odometry, estimator_source_error,
                         matrix_quaternion_xyzw, rpy_matrix, validate_stamp, vector)
    from .readiness import InitialReadiness
except ImportError:
    from frames import (OPTICAL_IN_SENSOR, convert_odometry, estimator_source_error,
                        matrix_quaternion_xyzw, rpy_matrix, validate_stamp, vector)
    from readiness import InitialReadiness

FIELDS = ('pose_frame', 'velocity_frame', 'position', 'q', 'velocity', 'angular_velocity',
          'position_variance', 'orientation_variance', 'velocity_variance')
SOURCE_FLAGS = ('cs_tilt_align', 'cs_yaw_align', 'cs_opt_flow', 'cs_rng_hgt', 'cs_rng_terrain',
                'cs_gnss_pos', 'cs_gnss_vel', 'cs_gps_hgt', 'cs_gnss_yaw', 'cs_aux_gpos',
                'cs_ev_pos', 'cs_ev_vel', 'cs_ev_hgt', 'cs_ev_yaw', 'cs_fake_pos',
                'cs_valid_fake_pos', 'cs_fake_hgt', 'cs_inertial_dead_reckoning',
                'cs_rng_fault', 'cs_in_air', 'cs_vehicle_at_rest')


def set_stamp(stamp, nanoseconds):
    stamp.sec, stamp.nanosec = divmod(int(nanoseconds), 1_000_000_000)


def transform(parent, child, xyz, quaternion):
    message = TransformStamped()
    message.header.frame_id, message.child_frame_id = parent, child
    message.transform.translation.x, message.transform.translation.y, message.transform.translation.z = map(float, xyz)
    message.transform.rotation.x, message.transform.rotation.y, message.transform.rotation.z, message.transform.rotation.w = map(float, quaternion)
    return message


class EstimatorAdapter(Node):
    def __init__(self, calibration, evidence, *, navigation=False):
        super().__init__('drona_px4_odometry', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.evidence = evidence
        evidence.mkdir(parents=True, exist_ok=True)
        self.log = (evidence / 'observations.jsonl').open('w')
        self.clock_ns = None
        self.clock_wall = None
        self.last_position = None
        self.last_flags = None
        self.last_odom_wall = None
        self.last_stamp_ns = None
        self.reset_counter = None
        self.published = 0
        self.received = 0
        self.rejected = 0
        self.last_rejection = None
        self.clock_skew = []
        self.ever_ready = False
        self.initialization = InitialReadiness(navigation=navigation)
        self.initializing_samples = 0
        self.reason = 'waiting for simulation clock and sensor-estimated state'
        self.latched_fault = None
        self.odom = self.create_publisher(Odometry, '/drona/odom', 10)
        self.health = self.create_publisher(DiagnosticArray, '/drona/localization/health', 10)
        self.dynamic_tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.publish_mounts(calibration)
        self.owned_subscriptions = [
            self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data),
            self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.on_odometry, qos_profile_sensor_data),
            self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_position, qos_profile_sensor_data),
            self.create_subscription(EstimatorStatusFlags, '/fmu/out/estimator_status_flags', self.on_flags, qos_profile_sensor_data),
        ]
        self.steady_clock = RclClock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(.1, self.publish_health, clock=self.steady_clock)
        self.event('configuration', source_clock='raw_simulation_microseconds; UXRCE_DDS_SYNCT=0 required',
                   pose_frame='odom/ENU', child_frame='base_link/FLU', calibration=str(calibration),
                   first_publication_gate=self.initialization.snapshot(),
                   covariance_assumptions='PX4 diagonal blocks rotated; cross-block independence assumed; angular-rate variance unavailable and represented conservatively as 1e6')

    def event(self, event, **fields):
        record = {'event': event, 'wall_monotonic_s': time.monotonic(), 'clock_ns': self.clock_ns, **fields}
        self.log.write(json.dumps(record, allow_nan=False)+'\n')
        self.log.flush()

    def publish_mounts(self, path):
        with path.open() as source:
            configuration = json.load(source)
        mounts = configuration.get('sensor_extrinsics')
        required = ('lidar_link', 'camera_link', 'optical_flow_link', 'rangefinder_link')
        if not isinstance(mounts, dict) or any(frame not in mounts for frame in required):
            raise ValueError('calibration must provide sensor_extrinsics for all four sensor frames')
        messages = []
        for frame in required:
            mount = mounts[frame]
            xyz = vector(mount['xyz_m'], 3, frame+' translation')
            rotation = rpy_matrix(mount['rpy_rad'])
            messages.append(transform('base_link', frame, xyz, matrix_quaternion_xyzw(rotation)))
        for parent, child in [('camera_link', 'camera_optical_frame'), ('optical_flow_link', 'optical_flow_optical_frame')]:
            messages.append(transform(parent, child, [0., 0., 0.], matrix_quaternion_xyzw(OPTICAL_IN_SENSOR)))
        self.static_tf.sendTransform(messages)

    def on_clock(self, message):
        stamp = message.clock.sec * 1_000_000_000 + message.clock.nanosec
        if self.clock_ns is not None and stamp < self.clock_ns:
            self.latched_fault = 'simulation clock reset; restart localisation and SLAM with a clean map'
            self.event('clock_reset', previous_ns=self.clock_ns, new_ns=stamp)
        self.clock_ns, self.clock_wall = stamp, time.monotonic()
        self.check_initial_health()

    def on_position(self, message):
        self.last_position = (message, time.monotonic())
        self.check_initial_health()

    def on_flags(self, message):
        self.last_flags = (message, time.monotonic())
        self.event('estimator_sources', source_timestamp_us=int(message.timestamp),
                   flags={key: bool(getattr(message,key)) for key in SOURCE_FLAGS})
        self.check_initial_health()

    def invalidate_initial_candidate(self,reason):
        if self.ever_ready:return
        previous=self.initialization.snapshot()
        self.initialization.invalidate(reason)
        self.reason=str(reason)
        if previous['candidate_reset_counter'] is not None:
            self.event('initialization_candidate_reset',reason=str(reason),previous_candidate=previous)

    def check_initial_health(self):
        if self.ever_ready:return
        error=self.prerequisite_error()
        if not error:error=self.initialization.continuity_error(self.clock_ns,time.monotonic())
        if error:self.invalidate_initial_candidate(error)

    def prerequisite_error(self):
        now = time.monotonic()
        if self.latched_fault:
            return self.latched_fault
        if self.clock_ns is None or self.clock_wall is None or now-self.clock_wall > 1.:
            return 'simulation clock missing/stale'
        if self.last_position is None or now-self.last_position[1] > 1.:
            return 'PX4 local position missing/stale'
        position = self.last_position[0]
        try:
            validate_stamp(position.timestamp, self.clock_ns)
        except ValueError as error:
            return str(error)
        if not all(getattr(position, key) for key in ('xy_valid', 'z_valid', 'v_xy_valid', 'v_z_valid')):
            return 'PX4 position/velocity validity incomplete'
        if position.dead_reckoning:
            return 'PX4 reports dead reckoning'
        if self.last_flags is None or now-self.last_flags[1] > 2.:
            return 'PX4 estimator source flags missing/stale'
        flags = self.last_flags[0]
        try:
            # DDS source flags are published at 4 Hz in patched SITL or on source/fault changes (pinned EKF2::PublishStatusFlags).
            validate_stamp(flags.timestamp, self.clock_ns, max_sim_age=1.25)
        except ValueError as error:
            return str(error)
        return estimator_source_error({key: bool(getattr(flags, key)) for key in SOURCE_FLAGS})

    def on_odometry(self, message):
        self.received += 1
        try:
            error = self.prerequisite_error()
            if error:
                raise ValueError(error)
            validate_stamp(message.timestamp, self.clock_ns)
            stamp_ns = validate_stamp(message.timestamp_sample, self.clock_ns)
            if self.last_stamp_ns is not None and stamp_ns <= self.last_stamp_ns:
                raise ValueError('odometry measurement timestamp stalled/reset')
            sample = {field: getattr(message, field) for field in FIELDS}
            converted = convert_odometry(sample)
            if self.reset_counter is not None and message.reset_counter != self.reset_counter:
                self.latched_fault = 'PX4 estimator reset; restart localisation and SLAM with a clean map'
                self.event('estimator_reset', previous=self.reset_counter, new=message.reset_counter)
                raise ValueError(self.latched_fault)
            if not self.ever_ready:
                if self.initialization.counter is not None and self.initialization.counter!=int(message.reset_counter):
                    self.invalidate_initial_candidate('estimator reset counter changed during initialization')
                if not self.initialization.observe(self.clock_ns,stamp_ns,int(message.reset_counter),time.monotonic()):
                    self.initializing_samples += 1
                    self.reason=self.initialization.reason
                    return
                self.event('initialization_ready',source_sample_us=int(message.timestamp_sample),
                    reset_counter=int(message.reset_counter),gate=self.initialization.snapshot())
            result = Odometry()
            result.header.frame_id, result.child_frame_id = 'odom', 'base_link'
            set_stamp(result.header.stamp, stamp_ns)
            result.pose.pose.position.x, result.pose.pose.position.y, result.pose.pose.position.z = converted['position']
            q = converted['orientation_xyzw']
            result.pose.pose.orientation.x, result.pose.pose.orientation.y, result.pose.pose.orientation.z, result.pose.pose.orientation.w = q
            result.twist.twist.linear.x, result.twist.twist.linear.y, result.twist.twist.linear.z = converted['linear_velocity_body']
            result.twist.twist.angular.x, result.twist.twist.angular.y, result.twist.twist.angular.z = converted['angular_velocity_body']
            result.pose.covariance, result.twist.covariance = converted['pose_covariance'], converted['twist_covariance']
            self.odom.publish(result)
            frame = transform('odom', 'base_link', converted['position'], q)
            set_stamp(frame.header.stamp, stamp_ns)
            self.dynamic_tf.sendTransform(frame)
            self.reset_counter, self.last_stamp_ns, self.last_odom_wall = message.reset_counter, stamp_ns, time.monotonic()
            self.published += 1
            self.ever_ready = True
            self.reason = 'OK'
            skew = (self.clock_ns-int(message.timestamp)*1000)*1e-9
            self.clock_skew.append(skew)
            if len(self.clock_skew) > 1000:
                self.clock_skew.pop(0)
            self.event('odometry', source_timestamp_us=int(message.timestamp), source_sample_us=int(message.timestamp_sample),
                       reset_counter=int(message.reset_counter), source_clock_skew_s=skew, position_enu=converted['position'],
                       orientation_xyzw=q, pose_variance_diagonal=[result.pose.covariance[i] for i in (0,7,14,21,28,35)])
        except (ValueError, KeyError, TypeError) as error:
            self.rejected += 1
            self.invalidate_initial_candidate(str(error))
            self.reason = str(error)
            if self.reason != self.last_rejection:
                self.event('odometry_rejected',reason=self.reason,source_timestamp_us=int(message.timestamp))
                self.last_rejection=self.reason

    def publish_health(self):
        self.check_initial_health()
        error = self.prerequisite_error()
        if not error and not self.ever_ready:
            error=self.initialization.reason
        if not error and self.ever_ready and (self.last_odom_wall is None or time.monotonic()-self.last_odom_wall > 1.):
            error = 'converted odometry missing/stale'
        if not error and self.last_stamp_ns is not None:
            try:
                validate_stamp(self.last_stamp_ns // 1000, self.clock_ns)
            except ValueError as exc:
                error = str(exc)
        ready = self.ever_ready and error is None and self.reason == 'OK'
        status = DiagnosticStatus()
        status.name, status.hardware_id = 'drona/localization', 'PX4_SITL_sensor_estimator'
        status.level = DiagnosticStatus.OK if ready else (DiagnosticStatus.ERROR if self.ever_ready or self.latched_fault else DiagnosticStatus.WARN)
        status.message = 'READY' if ready else ('DEGRADED: ' if self.ever_ready else 'INITIALIZING: ') + (error or self.reason)
        status.values = [KeyValue(key='ready', value=str(ready).lower()), KeyValue(key='published', value=str(self.published)),
                         KeyValue(key='rejected', value=str(self.rejected)), KeyValue(key='source_clock', value='raw_simulation_microseconds'),
                         KeyValue(key='reset_counter', value=str(self.reset_counter)), KeyValue(key='requires_restart', value=str(bool(self.latched_fault)).lower())]
        array = DiagnosticArray()
        if self.clock_ns:
            set_stamp(array.header.stamp, self.clock_ns)
        array.status = [status]
        self.health.publish(array)
        report = {'ready': ready, 'message': status.message, 'level': (status.level[0] if isinstance(status.level, bytes) else int(status.level)), 'received': self.received,
                  'published': self.published, 'rejected': self.rejected, 'clock_ns': self.clock_ns,
                  'clock_skew_min_s': min(self.clock_skew) if self.clock_skew else None,
                  'clock_skew_max_s': max(self.clock_skew) if self.clock_skew else None,
                  'reset_counter': self.reset_counter, 'latched_fault': self.latched_fault}
        report['initializing_samples']=self.initializing_samples
        report['initialization']=self.initialization.snapshot()
        temporary = self.evidence / 'status.tmp'
        temporary.write_text(json.dumps(report, indent=2)+'\n')
        temporary.replace(self.evidence / 'status.json')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--calibration', type=Path, required=True)
    parser.add_argument('--evidence', type=Path, required=True)
    parser.add_argument('--navigation-readiness',action='store_true')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    adapter = None
    try:
        adapter = EstimatorAdapter(args.calibration,args.evidence,navigation=args.navigation_readiness)
        rclpy.spin(adapter)
    except KeyboardInterrupt:
        pass
    finally:
        if adapter is not None:
            adapter.event('shutdown', published=adapter.published, rejected=adapter.rejected)
            adapter.log.close()
            adapter.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
