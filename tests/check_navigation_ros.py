#!/usr/bin/env python3
"""Actual ROS/DDS/TF navigation-observer fixtures, never simulated flight proof.

Publishes synthetic observations in an isolated ROS domain. The Observer receives
all messages through ROS subscriptions and tf2; callbacks are not invoked directly.
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from builtin_interfaces.msg import Time as TimeMessage
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

from navigation.grid import Grid
from navigation.observe import Observer


def stamp(seconds):
    ns = round(seconds*1e9)
    sec, nanosec = divmod(ns, 1_000_000_000)
    return TimeMessage(sec=sec, nanosec=nanosec)


def quaternion(message, yaw):
    message.x = message.y = 0.
    message.z, message.w = math.sin(yaw/2), math.cos(yaw/2)


def near(actual, expected, tolerance=1e-6):
    assert len(actual) == len(expected), (actual, expected)
    assert all(abs(a-b) < tolerance for a, b in zip(actual, expected)), (actual, expected)


class FixturePublisher(Node):
    def __init__(self):
        super().__init__('drona_navigation_observer_fixture',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', durable)
        self.odom_pub = self.create_publisher(Odometry, '/drona/odom', qos_profile_sensor_data)
        self.scan_pub = self.create_publisher(LaserScan, '/drona/sensors/lidar', qos_profile_sensor_data)
        self.health_pub = self.create_publisher(DiagnosticArray, '/drona/localization/health', 10)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 100)
        self.static_pub = self.create_publisher(TFMessage, '/tf_static', durable)
        self.source = 10.
        self.with_odom = True
        self.with_tf = True
        self.source_step = .02
        self.bad_covariance = self.bad_scan = False
        self.moving_tf_reference = None
        self.tf_roll = self.tf_pitch = self.vertical_velocity = 0.
        self.fixed_tf_stamp = None

    def publish(self):
        clock = Clock(clock=stamp(self.source))
        self.clock_pub.publish(clock)
        m = OccupancyGrid()
        m.header.frame_id, m.header.stamp = 'map', stamp(self.source)
        m.info.width = m.info.height = 100
        m.info.resolution = .1
        m.info.origin.position.x = m.info.origin.position.y = -4.
        m.info.origin.orientation.w = 1.
        m.data = [0]*10000
        self.map_pub.publish(m)
        if self.with_odom:
            odom = Odometry()
            odom.header.frame_id, odom.header.stamp = 'odom', stamp(self.source)
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x, odom.pose.pose.position.y = 1., 2.
            odom.pose.pose.position.z = 1.5
            quaternion(odom.pose.pose.orientation, math.pi/2)
            odom.pose.covariance = [0.]*36
            for i in (0, 7, 14, 21, 28, 35):
                odom.pose.covariance[i] = .01
            if self.bad_covariance:
                odom.pose.covariance[0] = -1.
            odom.twist.twist.linear.x = .1
            odom.twist.twist.linear.z = self.vertical_velocity
            self.odom_pub.publish(odom)
        scan = LaserScan()
        scan.header.frame_id, scan.header.stamp = 'lidar_link', stamp(self.source)
        scan.angle_min, scan.angle_increment = -math.pi, math.pi/180
        scan.angle_max = scan.angle_min+359*scan.angle_increment
        scan.range_min, scan.range_max = .05, 10.
        scan.ranges = [2.]*360
        if self.bad_scan:
            scan.ranges[17] = math.nan
        self.scan_pub.publish(scan)
        health = DiagnosticArray()
        health.header.stamp = stamp(self.source)
        status = DiagnosticStatus()
        status.level = bytes([0])
        status.name, status.message = 'fixture_estimator', 'READY fixture'
        status.values = [KeyValue(key='ready', value='true')]
        health.status = [status]
        self.health_pub.publish(health)
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = 'map', 'odom'
        # Match pinned SLAM's positive transform_time_offset. tf2 must actually
        # interpolate at the odometry source stamp, not use latest transform.
        transform.header.stamp = stamp(self.source+.2 if self.fixed_tf_stamp is None else self.fixed_tf_stamp)
        transform.transform.translation.x, transform.transform.translation.y = 3., -1.
        if self.moving_tf_reference is not None:
            transform.transform.translation.x += .1*(self.source+.2-self.moving_tf_reference)
        quaternion(transform.transform.rotation, math.pi/2)
        cr, sr = math.cos(self.tf_roll/2), math.sin(self.tf_roll/2)
        cp, sp = math.cos(self.tf_pitch/2), math.sin(self.tf_pitch/2)
        q = transform.transform.rotation
        cy, sy = q.w, q.z
        q.x, q.y = cy*cp*sr-sy*sp*cr, cy*sp*cr+sy*cp*sr
        q.z, q.w = sy*cp*cr-cy*sp*sr, cy*cp*cr+sy*sp*sr
        base = TransformStamped()
        base.header.frame_id, base.child_frame_id = 'odom', 'base_link'
        base.header.stamp = stamp(self.source)
        base.transform.translation.x, base.transform.translation.y = 1., 2.
        base.transform.translation.z = 1.5
        quaternion(base.transform.rotation, math.pi/2)
        if self.with_tf:
            self.tf_pub.publish(TFMessage(transforms=[transform, base]))
        mount = TransformStamped()
        mount.header.frame_id, mount.child_frame_id = 'base_link', 'lidar_link'
        mount.transform.translation.z = .1
        mount.transform.rotation.w = 1.
        self.static_pub.publish(TFMessage(transforms=[mount]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '74':
        parser.error('fixture requires isolated ROS_DOMAIN_ID=74; never run in active flight domain72')
    if args.output.exists() and any(args.output.iterdir()):
        parser.error('use a fresh fixture evidence directory')
    args.output.mkdir(parents=True, exist_ok=True)
    report = dict(scope='Actual ROS subscriptions and tf2 with synthetic fixtures only; no Gazebo/flight proof',
                  ros_domain_id=74, pass_=False, checks={}, errors=[])
    rclpy.init()
    publisher = observer = executor = None
    started = time.monotonic()
    try:
        publisher, observer = FixturePublisher(), Observer(args.output/'observer')
        executor = SingleThreadedExecutor()
        executor.add_node(publisher)
        executor.add_node(observer)

        def advance(seconds, predicate=None):
            deadline = time.monotonic()+seconds
            result = None
            while time.monotonic() < deadline:
                publisher.source += publisher.source_step
                publisher.publish()
                tick_end = time.monotonic()+.02
                while time.monotonic() < tick_end:
                    executor.spin_once(timeout_sec=.002)
                path = args.output/'observer/state.json'
                if path.exists():
                    result = json.loads(path.read_text())
                    if predicate is not None and predicate(result):
                        return result
            return result

        positive = advance(4., lambda state: state['ready'])
        assert positive and positive['ready'], positive
        near(positive['odom_position'], [1., 2., 1.5])
        near(positive['odom_velocity'], [0., .1, 0.])
        near(positive['map_pose'], [1., 0., math.pi])
        near(positive['map_from_odom']['translation'], [3., -1., 0.])
        assert abs(positive['map_from_odom']['yaw']-math.pi/2) < 1e-6
        assert .15 < positive['tf_stamp_sim_s']-positive['clock_sim_s'] < .25
        near(positive['scan']['mount_xy'], [0., 0.])
        assert abs(positive['scan']['mount_yaw']) < 1e-9
        snapshot = json.loads((args.output/'observer/map.json').read_text())
        expected_revision = Grid.from_snapshot(snapshot).revision
        assert positive['map_revision'] == expected_revision == snapshot['revision']
        (args.output/'positive.json').write_text(json.dumps(positive, indent=2)+'\n')
        report['checks']['rotated_pose_and_body_twist'] = True
        report['checks']['future_tf_stamp_interpolated_at_odom_stamp'] = True
        report['checks']['static_sensor_mount_received'] = True
        report['checks']['map_geometry_revision_matches_grid'] = True

        # Make latest and source-time transforms measurably different. This
        # rejects an implementation that merely applies Time()'s latest value.
        publisher.moving_tf_reference = publisher.source
        moving = advance(1., lambda state: state['ready'] and
                         state.get('odom_stamp_sim_s', 0) > publisher.moving_tf_reference+.3)
        assert moving and moving['ready'], moving
        expected_translation = 3.+.1*(moving['odom_stamp_sim_s']-publisher.moving_tf_reference)
        latest_translation = 3.+.1*(moving['tf_stamp_sim_s']-publisher.moving_tf_reference)
        assert abs(moving['map_from_odom']['translation'][0]-expected_translation) < 1e-6, moving
        assert abs(moving['map_from_odom']['translation'][0]-latest_translation) > .015, moving
        near(moving['map_pose'], [expected_translation-2., 0., math.pi])
        (args.output/'moving-tf-interpolation.json').write_text(json.dumps(moving, indent=2)+'\n')
        report['checks']['moving_tf_uses_odom_time_not_latest'] = True

        publisher.moving_tf_reference = None
        publisher.tf_roll, publisher.tf_pitch, publisher.vertical_velocity = .08, .12, .3
        tilted_at = publisher.source
        tilted = advance(1., lambda state: state['ready'] and
                         state.get('odom_stamp_sim_s', 0) > tilted_at+.3)
        assert tilted and tilted['ready'], tilted
        cr, sr = math.cos(.08), math.sin(.08)
        cp, sp = math.cos(.12), math.sin(.12)
        # Rz(pi/2) Ry(.12) Rx(.08), applied to odom position and twist.
        near(tilted['map_pose'], [3.-2.*cr+1.5*sr,
             -1.+cp+sp*(2.*sr+1.5*cr), math.atan2(sp*sr, -cr)])
        near(tilted['map_velocity'], [-.1*cr+.3*sr, sp*(.1*sr+.3*cr),
                                     cp*(.1*sr+.3*cr)])
        (args.output/'tilted-transform.json').write_text(json.dumps(tilted, indent=2)+'\n')
        report['checks']['tilted_tf_projects_altitude_velocity_and_heading'] = True
        publisher.tf_pitch = .5
        excessive = advance(1., lambda state: 'nonplanar map->odom' in state['reasons'])
        assert excessive and not excessive['ready'] and 'nonplanar map->odom' in excessive['reasons'], excessive
        report['checks']['excessive_tf_tilt_rejected'] = True
        publisher.tf_roll = publisher.tf_pitch = publisher.vertical_velocity = 0.
        assert advance(1., lambda state: state['ready'])['ready']

        publisher.with_odom = False
        stale = advance(.7, lambda state: not state['ready'] and any('odom stale' in r for r in state['reasons']))
        assert stale and not stale['ready'] and any('odom stale' in r for r in stale['reasons']), stale
        (args.output/'stale-odom.json').write_text(json.dumps(stale, indent=2)+'\n')
        report['checks']['stopped_odometry_rejected_while_clock_advances'] = True
        publisher.with_odom = True
        assert advance(1., lambda state: state['ready'])['ready']

        publisher.bad_covariance = True
        bad_cov = advance(.5, lambda state: not state['ready'] and 'invalid odometry/covariance' in state['reasons'])
        assert bad_cov and not bad_cov['ready'] and 'invalid odometry/covariance' in bad_cov['reasons'], bad_cov
        (args.output/'bad-covariance.json').write_text(json.dumps(bad_cov, indent=2)+'\n')
        report['checks']['malformed_covariance_rejected'] = True
        publisher.bad_covariance = False
        assert advance(1., lambda state: state['ready'])['ready']

        publisher.bad_scan = True
        bad_scan = advance(.5, lambda state: not state['ready'] and 'invalid LiDAR ranges' in state['reasons'])
        assert bad_scan and not bad_scan['ready'] and 'invalid LiDAR ranges' in bad_scan['reasons'], bad_scan
        (args.output/'bad-scan.json').write_text(json.dumps(bad_scan, indent=2)+'\n')
        report['checks']['nonfinite_lidar_rejected'] = True
        publisher.bad_scan = False
        assert advance(1., lambda state: state['ready'])['ready']

        publisher.source_step = .01
        publisher.fixed_tf_stamp = publisher.source+.2
        repeated_at = time.monotonic()
        duplicated = advance(.35, lambda state: state['ready'] and
                             time.monotonic()-repeated_at > .22)
        assert duplicated['ready'], duplicated
        assert abs(duplicated['tf_stamp_sim_s']-publisher.fixed_tf_stamp) < 1e-6
        assert duplicated['wall_monotonic_s']-duplicated['tf_receipt_wall_s'] < .1
        (args.output/'repeated-tf-publication.json').write_text(json.dumps(duplicated, indent=2)+'\n')
        report['checks']['repeated_recent_tf_counts_as_live_publication'] = True
        source_stale = advance(.5, lambda state: 'map->odom source scan stale/unaligned' in state['reasons'])
        assert source_stale and not source_stale['ready'], source_stale
        assert 'map->odom source scan stale/unaligned' in source_stale['reasons'], source_stale
        assert source_stale['wall_monotonic_s']-source_stale['tf_receipt_wall_s'] < .1
        (args.output/'repeated-tf-stale-source.json').write_text(json.dumps(source_stale, indent=2)+'\n')
        report['checks']['repeated_tf_cannot_refresh_stale_source_scan'] = True
        publisher.fixed_tf_stamp = None
        publisher.source_step = .02
        assert advance(1., lambda state: state['ready'])['ready']

        # Stop only dynamic TF. Keep odometry, scans, map, diagnostics and the
        # clock publishing. Half-rate simulation makes the old +.2s future TF
        # remain source-time-valid well past .2wall seconds, independently
        # distinguishing the new publication-wall gate from source-time checks
        # or tf2 extrapolation errors.
        publisher.with_tf = False
        publisher.source_step = .01
        stop_wall = time.monotonic()
        stop_sim = publisher.source
        stopped_tf = advance(.35, lambda state: not state['ready'] and
                             'map->odom stale/publication stopped' in state['reasons'])
        detected_wall = time.monotonic()-stop_wall
        assert stopped_tf and not stopped_tf['ready'], stopped_tf
        assert 'map->odom stale/publication stopped' in stopped_tf['reasons'], stopped_tf
        assert .15 < detected_wall <= .31, detected_wall
        source_age = stopped_tf['clock_sim_s']-stopped_tf['tf_stamp_sim_s']
        wall_age = stopped_tf['wall_monotonic_s']-stopped_tf['tf_receipt_wall_s']
        assert -.25 <= source_age <= 0, stopped_tf
        assert wall_age > .2, stopped_tf
        assert stopped_tf['clock_sim_s'] > stop_sim, stopped_tf
        assert stopped_tf['clock_sim_s']-stopped_tf['odom_stamp_sim_s'] <= .05, stopped_tf
        assert stopped_tf['clock_sim_s']-stopped_tf['scan_stamp_sim_s'] <= .05, stopped_tf
        assert stopped_tf['clock_sim_s']-stopped_tf['health_stamp_sim_s'] <= .05, stopped_tf
        stopped_tf['fixture_detection_wall_s'] = detected_wall
        stopped_tf['fixture_tf_source_age_sim_s'] = source_age
        stopped_tf['fixture_tf_publication_age_wall_s'] = wall_age
        (args.output/'stopped-tf-publication.json').write_text(json.dumps(stopped_tf, indent=2)+'\n')
        report['checks']['stopped_tf_rejected_by_wall_age_while_source_time_valid'] = True
        publisher.with_tf = True
        publisher.source_step = .02
        assert advance(1., lambda state: state['ready'])['ready']

        previous = publisher.source
        publisher.source -= 3.
        reversed_clock = advance(.5, lambda state: state['clock_reset'])
        assert reversed_clock and not reversed_clock['ready'] and reversed_clock['clock_reset'], reversed_clock
        (args.output/'clock-reversal.json').write_text(json.dumps(reversed_clock, indent=2)+'\n')
        publisher.source = previous+.1
        restored = advance(.4)
        assert restored and restored['clock_reset'] and not restored['ready'], restored
        (args.output/'clock-restored-still-latched.json').write_text(json.dumps(restored, indent=2)+'\n')
        report['checks']['clock_reversal_permanently_latched'] = True
    except Exception as error:
        report['errors'].append(type(error).__name__+': '+str(error))
    finally:
        if executor:
            executor.shutdown()
        for node in (observer, publisher):
            if node:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        report['pass'] = not report['errors'] and len(report['checks']) == 14
        del report['pass_']
        report['duration_wall_s'] = time.monotonic()-started
        (args.output/'result.json').write_text(json.dumps(report, indent=2)+'\n')
        print(json.dumps(report, indent=2))
    return 0 if report['pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
