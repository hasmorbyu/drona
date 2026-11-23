#!/usr/bin/env python3
"""ROS-node failure-detector fixtures only; not simulation integration evidence."""
import json
from pathlib import Path
import sys
import tempfile
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import rclpy
from localization.px4_odometry import EstimatorAdapter
from mapping.monitor import MappingMonitor
from rosgraph_msgs.msg import Clock
from px4_msgs.msg import VehicleLocalPosition,EstimatorStatusFlags,VehicleOdometry


def feed_state(adapter,source_us,counter,flow=True,invalid_pose=False):
    """Replay source metadata in actual ROS message classes; no Gazebo input."""
    clk=Clock();clk.clock.sec,clk.clock.nanosec=divmod(source_us*1000+4_000_000,1_000_000_000)
    adapter.on_clock(clk)
    pos=VehicleLocalPosition();pos.timestamp=source_us
    pos.xy_valid=pos.z_valid=pos.v_xy_valid=pos.v_z_valid=True
    adapter.on_position(pos)
    previous=adapter.last_flags[0] if adapter.last_flags else None
    if previous is None or source_us-previous.timestamp>=1_000_000 or previous.cs_opt_flow!=flow:
        flags=EstimatorStatusFlags();flags.timestamp=source_us
        flags.cs_tilt_align=flags.cs_yaw_align=flags.cs_rng_hgt=True
        flags.cs_opt_flow=flow;flags.cs_valid_fake_pos=not flow
        adapter.on_flags(flags)
    odom=VehicleOdometry();odom.timestamp=odom.timestamp_sample=source_us
    odom.pose_frame=0 if invalid_pose else 1;odom.velocity_frame=1
    odom.position=[source_us*1e-6,2.,-.32];odom.q=[1.,0.,0.,0.]
    odom.velocity=[0.,0.,0.];odom.angular_velocity=[0.,0.,0.]
    odom.position_variance=[.01,.01,.01];odom.orientation_variance=[.01,.01,.01]
    odom.velocity_variance=[.01,.01,.01];odom.reset_counter=counter
    adapter.on_odometry(odom)


rclpy.init()
try:
 with tempfile.TemporaryDirectory() as temp:
  adapter=EstimatorAdapter(ROOT/'simulation/phase2/vehicle_manifest.json',Path(temp)/'adapter')
  adapter.publish_health()
  status=json.loads((Path(temp)/'adapter/status.json').read_text())
  assert not status['ready'] and status['published']==0
  clk=Clock();clk.clock.sec=10;adapter.on_clock(clk)
  pos=VehicleLocalPosition();pos.timestamp=10_000_000
  pos.xy_valid=pos.z_valid=pos.v_xy_valid=pos.v_z_valid=True
  adapter.on_position(pos)
  flags=EstimatorStatusFlags();flags.timestamp=9_000_000
  flags.cs_tilt_align=flags.cs_yaw_align=flags.cs_opt_flow=flags.cs_rng_hgt=True
  adapter.on_flags(flags)
  # Pinned source1Hz heartbeat must not be confused with DDS5Hz ceiling.
  assert adapter.prerequisite_error() is None
  clk.clock.sec=11;adapter.on_clock(clk)
  assert adapter.prerequisite_error() is not None
  clk.clock.sec=1;adapter.on_clock(clk)
  assert adapter.latched_fault is not None
  adapter.publish_health();assert not json.loads((Path(temp)/'adapter/status.json').read_text())['ready']
  adapter.log.close();adapter.destroy_node()
  # Observed M08 startup: a short apparently-valid counter9 episode, flow loss,
  # counter12 reacquisition, then genuinely stable state. No early dynamic
  # odometry/TF may reach SLAM; any reset AFTER publication must still latch.
  adapter=EstimatorAdapter(ROOT/'simulation/phase2/vehicle_manifest.json',Path(temp)/'startup')
  for source_us in range(2_736_000,3_944_000,10_000):feed_state(adapter,source_us,9)
  feed_state(adapter,3_944_000,9)
  assert adapter.published==0 and adapter.reset_counter is None
  adapter.publish_health();status=json.loads((Path(temp)/'startup/status.json').read_text())
  assert not status['ready'] and status['level']==1 and status['message'].startswith('INITIALIZING:')
  feed_state(adapter,3_952_000,9,flow=False)
  assert adapter.initialization.start_ns is None and adapter.latched_fault is None
  for source_us in range(4_952_000,6_952_000,10_000):
   feed_state(adapter,source_us,12)
   assert adapter.published==0
  feed_state(adapter,6_952_000,12)
  assert adapter.published==1 and adapter.reset_counter==12 and adapter.last_stamp_ns==6_952_000_000
  adapter.publish_health();status=json.loads((Path(temp)/'startup/status.json').read_text())
  assert status['ready'] and status['level']==0
  rows=[json.loads(line) for line in (Path(temp)/'startup/observations.jsonl').read_text().splitlines()]
  first=next(row for row in rows if row['event']=='odometry')
  assert first['source_sample_us']==6_952_000 and abs(first['position_enu'][1]-6.952)<1e-6
  assert first['reset_counter']==12
  feed_state(adapter,6_962_000,13)
  assert adapter.published==1 and adapter.latched_fault is not None
  feed_state(adapter,6_972_000,13)
  assert adapter.published==1
  adapter.publish_health();status=json.loads((Path(temp)/'startup/status.json').read_text())
  assert not status['ready'] and status['level']==2 and status['latched_fault']
  adapter.log.close();adapter.destroy_node()
  # A decoded but invalid frame is not continuous healthy state. Likewise a
  # missing receipt heartbeat resets an unpublished candidate instead of
  # letting a subsequent valid sample inherit the preceding healthy interval.
  adapter=EstimatorAdapter(ROOT/'simulation/phase2/vehicle_manifest.json',Path(temp)/'invalid')
  for source_us in range(5_000_000,6_000_000,10_000):feed_state(adapter,source_us,9)
  assert adapter.initialization.start_ns==5_000_000_000 and adapter.published==0
  feed_state(adapter,6_000_000,9,invalid_pose=True)
  assert adapter.initialization.start_ns is None and adapter.latched_fault is None
  feed_state(adapter,6_010_000,9)
  assert adapter.initialization.start_ns==6_010_000_000
  position,received=adapter.last_position;adapter.last_position=(position,received-2)
  adapter.publish_health()
  assert adapter.initialization.start_ns is None and adapter.published==0
  adapter.log.close();adapter.destroy_node()
  monitor=MappingMonitor(Path(temp)/'monitor');result=monitor.write_status()
  assert not result['ready'] and not result['map_seen']
  monitor.observations.close();monitor.destroy_node()
 print('PASS actual ROS fixtures: initialization/byte diagnostics; stale+clock reset; counter9→flow loss→counter12 first publication at6.952sim; postpublication13 latch; invalid-frame/stale candidate reset; missing-map monitor')
finally:rclpy.shutdown()
