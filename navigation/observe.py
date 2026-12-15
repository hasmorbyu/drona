#!/usr/bin/env python3
"""Live ROS navigation observations only; no flight commands or simulator access."""
import argparse
import json
import math
from pathlib import Path
import time
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from navigation.grid import Grid, MAX_CELLS
from navigation.map_rows import dump_map
from navigation.window import planning_window
from localization.frames import quaternion_matrix_wxyz

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from diagnostic_msgs.msg import DiagnosticArray
from tf2_ros import Buffer, TransformListener, TransformException


def stamp_s(stamp):
    return (stamp.sec*1_000_000_000+stamp.nanosec)*1e-9


def atomic(path,value):
    temporary=path.with_suffix('.tmp')
    if 'data' in value:
        temporary.write_bytes(dump_map(value))
    else:
        temporary.write_text(json.dumps(value,allow_nan=False)+'\n')
    temporary.replace(path)


def yaw_of(q):
    values=[q.x,q.y,q.z,q.w]
    if not all(math.isfinite(v) for v in values) or abs(sum(v*v for v in values)-1)>.02:
        raise ValueError('invalid unit quaternion')
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


class NavigationTransformListener(TransformListener):
    """Measure receipt of the actual dynamic map←odom TF stream."""
    def __init__(self, buffer, node):
        self.map_receipt = None
        super().__init__(buffer, node)

    def callback(self, data):
        super().callback(data)
        wall = time.monotonic()
        for transform in data.transforms:
            if transform.header.frame_id == 'map' and transform.child_frame_id == 'odom':
                stamp = stamp_s(transform.header.stamp)
                if self.map_receipt is None or stamp >= self.map_receipt[0]:
                    self.map_receipt = stamp, wall


class Observer(Node):
    def __init__(self,output,windowed=False):
        self.windowed=windowed
        super().__init__('drona_navigation_observer',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.output=output;output.mkdir(parents=True,exist_ok=True)
        self.odom=self.scan=self.map_state=self.health=None
        self.map_slot=0
        self.revision=None;self.previous_clock=None;self.clock_reset=False
        self.buffer=Buffer();self.listener=NavigationTransformListener(self.buffer,self)
        durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.handles=[self.create_subscription(OccupancyGrid,'/map',self.on_map,durable),
          self.create_subscription(Odometry,'/drona/odom',self.on_odom,qos_profile_sensor_data),
          self.create_subscription(LaserScan,'/drona/sensors/lidar',self.on_scan,qos_profile_sensor_data),
          self.create_subscription(DiagnosticArray,'/drona/localization/health',self.on_health,10)]
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.timer=self.create_timer(.05,self.snapshot,clock=self.steady)

    def on_map(self,m):
        now=time.monotonic()
        try:
            values=list(m.data);p=m.info.origin.position;q=m.info.origin.orientation
            if m.header.frame_id!='map' or not 0<m.info.width*m.info.height<=MAX_CELLS*(2 if self.windowed else 1) or len(values)!=m.info.width*m.info.height:
                raise ValueError('invalid grid dimensions/frame')
            if not math.isfinite(m.info.resolution) or not .01<=m.info.resolution<=.5:
                raise ValueError('invalid grid resolution/data')
            if not all(math.isfinite(v) for v in [p.x,p.y,p.z]) or abs(p.z)>.01:raise ValueError('nonplanar grid')
            yaw=yaw_of(q)
            if abs(q.x)>.001 or abs(q.y)>.001:raise ValueError('tilted grid')
            data={'frame_id':'map','stamp_ns':int(round(stamp_s(m.header.stamp)*1e9)),
                  'resolution':m.info.resolution,'width':m.info.width,'height':m.info.height,
                  'origin':{'position':[p.x,p.y,p.z],'quaternion_xyzw':[q.x,q.y,q.z,q.w]},'data':values,
                  'source':'Live SLAM Toolbox, no world geometry'}
            if self.windowed:
                data=planning_window(data,yaw)
            # ROS int8 cells are validated here. Only the pilot needs
            # the per-row obstacle index for queries on this snapshot.
            cells=np.asarray(m.data)
            if cells.min() < -1 or cells.max() > 100:
                raise ValueError('invalid occupancy values')
            if max(abs(v) for v in data['origin']['position'][:2])>1e9:
                raise ValueError('out of bounds map origin')
            _,revision=Grid.snapshot_geometry(data)
            data['revision']=revision
            # Publish a complete slot before advertising it in state.json.
            # Keep the prior slot readable during the callback/timer gap.
            slot = 1-self.map_slot
            path = self.output/f'map-{slot}.json'
            atomic(path,data)
            alias = self.output/'map.link'
            alias.unlink(missing_ok=True)
            alias.hardlink_to(path)
            alias.replace(self.output/'map.json')
            self.map_slot = slot
            self.revision=revision;self.map_state=(m,now,None)
        except (ValueError,TypeError) as e:self.map_state=(m,now,str(e))

    def on_odom(self,m):self.odom=(m,time.monotonic())
    def on_scan(self,m):self.scan=(m,time.monotonic())
    def on_health(self,m):self.health=(m,time.monotonic())

    def snapshot(self):
        wall=time.monotonic();clock=self.get_clock().now().nanoseconds*1e-9
        if self.previous_clock is not None and clock<self.previous_clock:self.clock_reset=True
        self.previous_clock=clock
        result={'schema_version':1,'wall_monotonic_s':wall,'clock_sim_s':clock,
                'ready':False,'clock_reset':self.clock_reset,'map_revision':self.revision,'map_slot':self.map_slot,'reasons':[]}
        reasons=result['reasons']
        if self.clock_reset:reasons.append('clock reset requires clean restart')
        for name,item,maximum in [('odom',self.odom,.2),('scan',self.scan,.2),('map',self.map_state,2.5)]:
            if item is None:reasons.append(name+' missing');continue
            stamp=stamp_s(item[0].header.stamp);result[name+'_stamp_sim_s']=stamp
            result[name+'_receipt_wall_s']=item[1]
            if not -.05<=clock-stamp<=maximum or not 0<=wall-item[1]<=(2.5 if name=='map' else 1):reasons.append(name+' stale/unaligned')
        if self.map_state and self.map_state[2]:reasons.append(self.map_state[2])
        if not self.health or wall-self.health[1]>1:reasons.append('localization health missing/stale')
        else:
            result['health_stamp_sim_s']=stamp_s(self.health[0].header.stamp)
            result['health_receipt_wall_s']=self.health[1]
            if not -.05<=clock-result['health_stamp_sim_s']<=1:reasons.append('localization health source stale/unaligned')
            statuses=self.health[0].status
            good=False
            if statuses:
                result['localization_message']=statuses[0].message
                level=statuses[0].level
                if isinstance(level,bytes):level=level[0]
                values={v.key:v.value for v in statuses[0].values}
                good=level==0 and values.get('ready')=='true'
            if not good:reasons.append('localization unhealthy')
        try:
            if self.odom:
                m=self.odom[0];p=m.pose.pose.position;q=m.pose.pose.orientation
                if m.header.frame_id!='odom' or m.child_frame_id!='base_link':raise ValueError('invalid odometry frames')
                yaw=yaw_of(q)
                pose=[p.x,p.y,p.z];cov=list(m.pose.covariance)
                if not all(math.isfinite(v) for v in pose+cov) or any(cov[i]<0 for i in (0,7,14,21,28,35)):raise ValueError('invalid odometry/covariance')
                # Full quaternion rotation: ROS Odometry twist is body FLU.
                odom_from_body=quaternion_matrix_wxyz([q.w,q.x,q.y,q.z])
                v=m.twist.twist.linear;velocity=odom_from_body@np.array([v.x,v.y,v.z])
                if not np.isfinite(velocity).all():raise ValueError('invalid velocity')
                result.update(odom_position=pose,odom_yaw=yaw,odom_velocity=velocity.tolist(),pose_covariance=cov)
                latest=self.buffer.lookup_transform('map','odom',Time())
                latest_stamp=stamp_s(latest.header.stamp)
                result['tf_stamp_sim_s']=latest_stamp
                receipt=self.listener.map_receipt
                if receipt is None or receipt[0]!=latest_stamp:
                    raise ValueError('map->odom receipt missing or unaligned')
                result['tf_receipt_wall_s']=receipt[1]
                if not 0<=wall-receipt[1]<=.2:
                    raise ValueError('map->odom stale/publication stopped')
                # SLAM Toolbox adds .2 s to the last source scan stamp
                # (mapping/slam.yaml transform_timeout, restamp_tf=false).
                # Repeated publication cannot extend that scan's validity.
                if not -.25<=clock-latest_stamp<=0:
                    raise ValueError('map->odom source scan stale/unaligned')
                transform=self.buffer.lookup_transform('map','odom',Time.from_msg(m.header.stamp))
                t=transform.transform.translation;r=transform.transform.rotation;theta=yaw_of(r)
                if not all(math.isfinite(v) for v in [t.x,t.y,t.z]) or abs(r.x)>.1 or abs(r.y)>.1:raise ValueError('nonplanar map->odom')
                quaternion=[r.w,r.x,r.y,r.z]
                map_from_odom=quaternion_matrix_wxyz(quaternion)
                translation=[t.x,t.y,t.z]
                map_position=map_from_odom@pose+translation
                forward=map_from_odom@odom_from_body[:,0]
                if math.hypot(*forward[:2]) < .5:
                    raise ValueError('map heading projection is degenerate')
                result['map_from_odom']={'translation':translation,'yaw':theta,
                                         'quaternion_wxyz':quaternion,'stamp_sim_s':latest_stamp}
                result['map_pose']=[*map_position[:2], math.atan2(forward[1],forward[0])]
                result['map_velocity']=(map_from_odom@velocity).tolist()
                result['odom_forward']=odom_from_body[:,0].tolist()
            if self.scan:
                m=self.scan[0]
                if m.header.frame_id!='lidar_link' or len(m.ranges)<16:raise ValueError('invalid LiDAR frame/data')
                if not all(math.isfinite(v) for v in [m.angle_min,m.angle_increment,m.range_min,m.range_max]) or m.angle_increment<=0 or not 0<m.range_min<m.range_max:raise ValueError('invalid LiDAR metadata')
                ranges=list(m.ranges)
                if any(math.isnan(v) or v==float('-inf') or (math.isfinite(v) and not m.range_min<=v<=m.range_max) for v in ranges):raise ValueError('invalid LiDAR ranges')
                mount=self.buffer.lookup_transform('base_link','lidar_link',Time()).transform
                if not all(math.isfinite(v) for v in [mount.translation.x,mount.translation.y,mount.translation.z]):raise ValueError('invalid LiDAR mount')
                result['scan']={'ranges':[v if math.isfinite(v) else None for v in ranges],
                  'angle_min':m.angle_min,'angle_increment':m.angle_increment,'range_min':m.range_min,'range_max':m.range_max,
                  'mount_xy':[mount.translation.x,mount.translation.y],'mount_yaw':yaw_of(mount.rotation)}
        except (ValueError,TypeError,TransformException) as e:reasons.append(str(e))
        result['ready']=not reasons and 'map_pose' in result and 'scan' in result
        atomic(self.output/'state.json',result)
        return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--output',type=Path,required=True);p.add_argument('--windowed',action='store_true');a=p.parse_args()
    rclpy.init();node=Observer(a.output,a.windowed)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.snapshot();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return 0

if __name__=='__main__':raise SystemExit(main())
