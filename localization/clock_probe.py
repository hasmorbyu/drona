#!/usr/bin/env python3
"""Read-only measurement of PX4 raw timestamps against the simulation clock."""
import argparse,json,time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleOdometry,EstimatorStatusFlags,VehicleLocalPosition
from rosgraph_msgs.msg import Clock
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--duration',type=float,default=5);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
if not 0<a.duration<=120:p.error('duration must be (0,120]')
rclpy.init();n=rclpy.create_node('drona_phase2_clock_probe');clock={'ns':None};samples=[];flags=[];positions=[]
def onclock(m):clock['ns']=m.clock.sec*10**9+m.clock.nanosec
def odom(m):
 if clock['ns'] is not None:samples.append({'clock_ns':clock['ns'],'timestamp_us':m.timestamp,'sample_us':m.timestamp_sample,'skew_s':(clock['ns']-m.timestamp*1000)*1e-9,'sample_age_s':(clock['ns']-m.timestamp_sample*1000)*1e-9,'pose_frame':m.pose_frame,'velocity_frame':m.velocity_frame,'reset_counter':m.reset_counter,'position':[float(x) for x in m.position],'position_variance':[float(x) for x in m.position_variance]})
def status(m):flags.append({k:getattr(m,k) for k in m.get_fields_and_field_types() if k.startswith('cs_')})
def position(m):positions.append({k:getattr(m,k) for k in ['timestamp','xy_valid','z_valid','v_xy_valid','v_z_valid','dead_reckoning']})
subs=[n.create_subscription(Clock,'/clock',onclock,qos_profile_sensor_data),n.create_subscription(VehicleOdometry,'/fmu/out/vehicle_odometry',odom,qos_profile_sensor_data),n.create_subscription(EstimatorStatusFlags,'/fmu/out/estimator_status_flags',status,qos_profile_sensor_data),n.create_subscription(VehicleLocalPosition,'/fmu/out/vehicle_local_position_v1',position,qos_profile_sensor_data)]
start=time.monotonic()
try:
 while time.monotonic()-start<a.duration:rclpy.spin_once(n,timeout_sec=.05)
finally:n.destroy_node();rclpy.shutdown()
d={'scope':'Raw sensor-estimator DDS/clock only; no flight or mapping verdict','samples':samples,'flags':flags,'local_positions':positions,'matching_sim_clock':bool(samples) and max(abs(s['skew_s']) for s in samples)<.2,'skew_min_s':min((s['skew_s'] for s in samples),default=None),'skew_max_s':max((s['skew_s'] for s in samples),default=None)}
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(d,indent=2));print({k:v for k,v in d.items() if k not in ['samples','flags','local_positions']})
