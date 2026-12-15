#!/usr/bin/env python3
"""Single-owner Phase3 SITL navigation adapter using live SLAM and sensor state.

Planner/guidance are hardware-independent; this explicit developer adapter only
accepts the owned local SITL process. No simulator pose or world layout inputs.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT));sys.path.insert(0,str(ROOT/'infra'))
from flight_gps_denied import Pilot, Abort, health_error
from development_interlock import progress_error
from pymavlink import mavutil
from navigation.grid import Grid
from navigation.map_rows import load_map
from navigation.centring import centred_aim
from navigation.obstacles import scan_hits, add_obstacles, blocking_hits
from navigation.vehicle import guarded_radius
from navigation.guidance import mission_heading_reference
from navigation.planner import plan
from navigation.guidance import follow_path, rotate_vector, limit_velocity
from navigation.safety import Limits, SafetyState, SampleStamp, assess, scan_clearance
from localization.frames import quaternion_matrix_wxyz


def wrap(angle):return math.atan2(math.sin(angle),math.cos(angle))


def load_goals(path):
    data=json.loads(path.read_text())
    if data.get('purpose')!='development_navigation_test' or data.get('frame') not in ('map','initial_map'):
        raise ValueError('explicit development navigation goals/frame required')
    goals=data.get('goals');extent=data.get('max_displacement_m',8.)
    if isinstance(extent,bool) or not isinstance(extent,(int,float)) or not math.isfinite(extent) or not .5<=extent<=12:
        raise ValueError('invalid bounded development extent')
    if not isinstance(goals,list) or not 1<=len(goals)<=50:raise ValueError('1..50 developer goals required')
    ids=set()
    for g in goals:
        xy=g.get('xy_m');identifier=g.get('goal_id');timeout=g.get('timeout_s',60.)
        if not isinstance(identifier,str) or not identifier or len(identifier)>80 or identifier in ids:raise ValueError('unique bounded goal_id required')
        ids.add(identifier)
        if not isinstance(xy,list) or len(xy)!=2 or not all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) for v in xy):raise ValueError('finite XY goal required')
        if data['frame']=='initial_map' and math.hypot(*xy)>extent-.1:raise ValueError('goal exceeds developer envelope')
        if not isinstance(timeout,(int,float)) or isinstance(timeout,bool) or not math.isfinite(timeout) or not 2<=timeout<=120:raise ValueError('goal timeout outside2..120s')
        if 'yaw_rad' in g and (isinstance(g['yaw_rad'],bool) or not isinstance(g['yaw_rad'],(int,float)) or not math.isfinite(g['yaw_rad'])):raise ValueError('finite optional yaw required')
    return data


class NavigationPilot(Pilot):
    def __init__(self,args):
        super().__init__(args)
        self.limits=Limits();self.previous_velocity=(0.,0.);self.previous_yaw=None
        self.grid=None;self.map_bytes=None;self.map_snapshot=None
        self.navroot=args.output.parent/'navigation';self.navroot.mkdir(exist_ok=False)
        (self.navroot/'maps').mkdir()
        self.fault_recorded=False;self.last_safety=None
        self.control_wall=None;self.control_sim=None
        self.last_heartbeat_poll=0.
        self.executor=ThreadPoolExecutor(max_workers=1,thread_name_prefix="drona-plan")

    def pump(self,seconds):
        supervisor=getattr(self,'supervisor_pid',None)
        if supervisor and not self.cleaning and self.phase!='land' and os.getppid()!=supervisor:
            raise Abort('navigation supervisor lost')
        # HEARTBEAT is fixed at1Hz in pinned PX4 and has no source timestamp.
        # Standard REQUEST_MESSAGE obtains an actual firmware response; it does
        # not fabricate state or weaken the unchanged1.5wallsecond watchdog.
        now=time.monotonic()
        if now-self.last_heartbeat_poll>=.4:
            self.command(mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,0)
            self.last_heartbeat_poll=now
            self.record(event='HEARTBEAT_REQUEST',message_id=0)
        super().pump(seconds)

    def observation(self,require_ready=True):
        s=json.loads((self.args.observations/'state.json').read_text())
        now=time.monotonic()
        if s.get('schema_version')!=1 or not isinstance(s.get('wall_monotonic_s'),(int,float)) or not 0<=now-s['wall_monotonic_s']<=.2:
            raise RuntimeError('navigation observation missing/stale')
        if require_ready and s.get('ready') is not True:raise RuntimeError('navigation observations unhealthy: '+str(s.get('reasons')))
        return s

    def current_grid(self,s):
        if self.grid is None or self.grid.revision!=s['map_revision']:
            slot=s.get('map_slot')
            if 'map_slot' in s and (type(slot) is not int or slot not in (0,1)):
                raise RuntimeError('invalid map slot')
            name='map.json' if slot is None else f'map-{slot}.json'
            raw=(self.args.observations/name).read_bytes();m=load_map(raw)
            if m.get('revision')!=s['map_revision']:raise RuntimeError('atomic map/state revision convergence pending')
            grid=Grid.from_snapshot(m)
            if grid.revision!=s['map_revision']:raise RuntimeError('map revision does not match geometry')
            self.grid=grid;self.map_bytes=raw
            path=self.navroot/'maps'/(grid.revision+'.json')
            if not path.exists():path.write_bytes(raw)
            elif path.read_bytes()!=raw:
                # Timestamp may update for unchanged geometry; preserve original
                # archived bytes and use its exact hash for this revision.
                old=json.loads(path.read_bytes())
                if old['data']!=m['data'] or old['origin']!=m['origin']:raise RuntimeError('map revision collision')
            self.map_snapshot=path
        return self.grid

    def plan_event(self,result,start,goal,s,*,revalidated=False,snapshot=None):
        snapshot=snapshot or self.map_snapshot
        self.record(event='NAV_PLAN',source_sim_s=s['odom_stamp_sim_s'],
            status=result.status,path=list(result.path),map_revision=result.map_revision,
            elapsed_s=result.elapsed_s,minimum_clearance_m=result.minimum_clearance_m,
            radius_m=self.planning_radius,map_snapshot=str(snapshot.relative_to(self.args.output.parent)),
            map_snapshot_sha256=hashlib.sha256(snapshot.read_bytes()).hexdigest(),
            start_map_xy_m=list(start),goal_map_xy_m=list(goal),reason=result.reason,
            cached_path_revalidated=revalidated)

    def transition(self,action,reason,s=None):
        value=(action,reason)
        if self.last_safety!=value:
            self.record(event='SAFETY_TRANSITION',action=action,reason=reason,
                        source_sim_s=s.get('odom_stamp_sim_s') if s else None)
            self.last_safety=value

    def send_velocity(self,velocity,yaw,z,s,*,action='GO',reason='HEALTHY',emergency=False):
        pos=self.state.get('LOCAL_POSITION_NED')
        stamp=int(s.get('odom_stamp_sim_s',0)*1000) if s else (pos[1].time_boot_ms if pos else 0)
        vx,vy=velocity
        # XY velocity +fixed local Z position+yaw. No XY position, vertical
        # velocity, acceleration or yaw-rate fields are active in this mask.
        mask=(mavutil.mavlink.POSITION_TARGET_TYPEMASK_X_IGNORE|mavutil.mavlink.POSITION_TARGET_TYPEMASK_Y_IGNORE|
          mavutil.mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE|mavutil.mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE|
          mavutil.mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE|mavutil.mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE|
          mavutil.mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
        self.conn.mav.set_position_target_local_ned_send(stamp,1,1,mavutil.mavlink.MAV_FRAME_LOCAL_NED,
          mask,0,0,z,vy,vx,0,0,0,0,yaw,0)
        ages={}
        if s:
            clock=s['clock_sim_s'];now=time.monotonic()
            for name in ('odom','map','scan','tf','health'):
                ages[name+'_sim']=clock-s.get(name+'_stamp_sim_s',-1e6)
                ages[name+'_wall']=now-s.get(name+'_receipt_wall_s',-1e6)
        self.record(event='NAV_COMMAND',source_sim_s=s.get('odom_stamp_sim_s') if s else None,
          clock_sim_s=s.get('clock_sim_s') if s else None,type_mask=mask,altitude_target_z_ned_m=z,
          velocity_odom_enu_mps=list(velocity),velocity_ned_mps=[vy,vx],yaw_ned_rad=yaw,
          map_revision=s.get('map_revision') if s else None,ages=ages,
          safety_action=action,safety_reason=reason,emergency_command=emergency)
        self.previous_velocity=tuple(velocity);self.previous_yaw=yaw
        self.control_wall=time.monotonic();self.control_sim=s.get('clock_sim_s') if s else None

    def emergency_zero(self,reason):
        # Immediate zero setpoint/LAND overrides normal command slew if source
        # state is untrustworthy. PX4 retains its bounded physical controllers.
        if not self.arm_requested:return
        try:s=self.observation(False)
        except (OSError,ValueError,RuntimeError):s=None
        yaw=self.previous_yaw if self.previous_yaw is not None else self.state['ATTITUDE'][1].yaw
        self.transition('LAND',reason,s)
        self.send_velocity((0.,0.),yaw,self.origin[2]-1.2,s,action='LAND',reason=reason,emergency=True)

    def safety_state(self,s,clearance,goal_direction):
        now=time.monotonic();clock=s['clock_sim_s']
        samples={name:SampleStamp(s[name+'_stamp_sim_s'],s[name+'_receipt_wall_s']) for name in ('odom','scan','map','tf')}
        for name,kind,key,scale in [('flow','OPTICAL_FLOW_RAD','time_usec',1e-6),('range','DISTANCE_SENSOR','time_boot_ms',.001),('innovation','ESTIMATOR_STATUS','time_usec',1e-6)]:
            wall,m=self.state[kind];samples[name]=SampleStamp(getattr(m,key)*scale,wall)
        flow=self.state['OPTICAL_FLOW_RAD'][1];rng=self.state['DISTANCE_SENSOR'][1];est=self.state['ESTIMATOR_STATUS'][1]
        scan=s['scan'];mount=scan['mount_xy']
        # This profile has a centred scan. Never silently ignore an offset.
        if math.hypot(*mount)>.001 or abs(scan['mount_yaw'])>.001:raise RuntimeError('unsupported offset/rotated LiDAR mounting')
        direction=goal_direction if math.hypot(*goal_direction)>1e-5 else (1.,0.)
        # The caller expresses the requested direction in the same odom
        # horizontal plane used for braking and the PX4 velocity command.
        body=rotate_vector(direction,-s['odom_yaw'])
        ranges=[v if v is not None else math.inf for v in scan['ranges']]
        actual_body=rotate_vector(tuple(s['odom_velocity'][:2]),-s['odom_yaw'])
        route_travel, actual_travel = (scan_clearance(ranges,scan['angle_min'],scan['angle_increment'],direction_body,
            scan['range_min'],scan['range_max'],self.limits.reserved_radius_m)
            for direction_body in (body,actual_body))
        attitude=self.state['ATTITUDE'][1]
        if math.acos(max(-1.,min(1.,math.cos(attitude.roll)*math.cos(attitude.pitch))))>math.radians(10):raise RuntimeError('bounded horizontal-scan tilt envelope exceeded')
        variance=s['pose_covariance'];pos=self.valid()
        # Full segment returns are useful even before the occupied map updates.
        # Check the intended route and preserve the separate braking check on
        # the direction of actual movement.
        route_blocked = bool(route_travel+1e-6 < math.hypot(*goal_direction))
        return SafetyState(clock,now,samples,tuple(s['odom_velocity'][:2]),-(pos.z-self.origin[2]),1.2,
          (variance[0],variance[7]),self.authority_until,clearance,min(route_travel,actual_travel),flow.quality,rng.current_distance*.01,
          est.vel_ratio,health_error(est.flags) is None,s.get('ready') is True,'map_from_odom' in s,
          range_min_m=rng.min_distance*.01,range_max_m=rng.max_distance*.01,
          clock_reset=s.get('clock_reset',False),route_scan_blocked=route_blocked)

    def configure_limits(self):
        limits={'MPC_XY_VEL_MAX':.3,'MPC_ACC_HOR':.3,'MPC_Z_VEL_MAX_UP':.3,'MPC_Z_VEL_MAX_DN':.3}
        for key,value in limits.items():self.conn.mav.param_set_send(1,1,key.encode(),value,mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        self.pump(.5)
        for key in limits:
            self.params.pop(key,None);self.conn.mav.param_request_read_send(1,1,key.encode(),-1)
        self.pump(1)
        good=all(key in self.params and math.isclose(self.params[key],v,abs_tol=1e-5) for key,v in limits.items())
        self.record(flight_limit_verification={'pass':good,'actual':{key:self.params.get(key) for key in limits}})
        if not good:raise RuntimeError('navigation PX4 flight limits not verified')

    def takeoff_to_hover(self,x,y,z,yaw):
        # Simulated flight time can lag wall time on a busy host. Keep
        # a separate hard wall limit in case the simulator stalls.
        mission = getattr(self.args,'mission',False)
        deadline = time.monotonic()+(40 if mission else 25)
        start_ms = previous_ms = self.valid().time_boot_ms if mission else None
        stable_since = None
        while time.monotonic() < deadline:
            self.hold(.05,x,y,z,yaw)
            pos = self.valid()
            if mission:
                if pos.time_boot_ms < previous_ms or pos.time_boot_ms-start_ms >= 25000:
                    raise RuntimeError('takeoff source clock reset or timeout')
                previous_ms = pos.time_boot_ms
            if (abs(pos.z-z) <= .15 and abs(pos.vz) <= .06
                    and math.hypot(pos.x-x,pos.y-y) <= .12):
                now = time.monotonic()
                if stable_since is None:
                    stable_since = now
                    stable_ms = previous_ms
                if now-stable_since >= 1.5 and (not mission or previous_ms-stable_ms >= 1500):
                    self.observation()
                    self.record(event='HOVER_SETTLED',altitude_error_m=pos.z-z,vertical_speed_mps=pos.vz)
                    return
            else:
                stable_since = None
        raise RuntimeError('navigation takeoff did not acquire stable hover')

    def run(self):
        goals=load_goals(self.args.goals)
        manifest=json.loads(self.args.launch.read_text())
        vehicle=self.args.launch.parent/'resources/drona_quad/model.sdf'
        if hashlib.sha256(vehicle.read_bytes()).hexdigest()!=manifest['model_sha256']:
            raise RuntimeError('snapshotted vehicle geometry hash mismatch')
        self.limits=Limits(footprint_radius_m=guarded_radius(vehicle))
        # Reuse unchanged Phase2 owned-SITL, no-GNSS actual parameter, sensor,
        # freshness and initial convergence checks; this mode never arms.
        self.args.check_only=True
        super().run()
        self.args.check_only=False
        self.configure_limits();self.wait_for_prearm_mapping()
        # The fine grid needs additional independent scans while disarmed.
        # Keep a finite deadline and report the last failed predicate.
        deadline=time.monotonic()+(30 if getattr(self.args,'mission',False) else 10)
        while True:
            try:
                s=self.observation();grid=self.current_grid(s)
                clearance=grid.clearance(*s['map_pose'][:2])
                if clearance <= self.limits.reserved_radius_m+.05:
                    raise RuntimeError(f'initial footprint clearance {clearance:.4f} m')
                break
            except (OSError,ValueError,RuntimeError) as error:
                if time.monotonic()>=deadline:
                    raise RuntimeError(f'bounded navigation observation convergence failed: {error}') from error
                self.pump(.05)
        pos=self.valid();self.origin=(pos.x,pos.y,pos.z);self.max_extent=float(goals.get('max_displacement_m',8))
        initial=s['map_pose'];self.planning_radius=self.limits.reserved_radius_m+.05
        targets=[]
        for g in goals['goals']:
            delta=rotate_vector(tuple(g['xy_m']),initial[2]) if goals['frame']=='initial_map' else None
            target=(initial[0]+delta[0],initial[1]+delta[1]) if delta is not None else tuple(g['xy_m'])
            if math.dist(initial[:2],target)>self.max_extent-.1:raise ValueError('goal outside initial map extent bound')
            heading=initial[2]+g.get('yaw_rad',0.) if goals['frame']=='initial_map' else g.get('yaw_rad',initial[2])
            targets.append((g,target,wrap(heading)))
        self.record(event='NAV_FRAME_CALIBRATION',source_sim_s=s['odom_stamp_sim_s'],map_from_odom=s['map_from_odom'],
          initial_map_pose=initial,initial_odom_pose=[*s['odom_position'][:2],s['odom_yaw']],
          initial_odom_z_m=s['odom_position'][2],initial_odom_forward=s['odom_forward'],
          target_odom_z_m=1.2-self.origin[2],origin_ned_m=list(self.origin),
          limits=asdict(self.limits),planning_radius_m=self.planning_radius)
        first=plan(grid,tuple(s['map_pose'][:2]),targets[0][1],self.planning_radius,timeout_s=.08)
        self.plan_event(first,tuple(s['map_pose'][:2]),targets[0][1],s)
        if first.status!='SUCCESS':raise RuntimeError('prearm first navigation goal has no safe known-free route: '+first.status)
        yaw0=self.state['ATTITUDE'][1].yaw;x,y,z=self.origin
        self.phase='prestream';self.hold(3,x,y,z,yaw0)
        self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,1,6);self.pump(.3)
        self.valid();self.observation()
        error=progress_error(self.args.mapping_health,self.args.sensor_health)
        if error:raise RuntimeError('prearm navigation interlock: '+error)
        if self.state['HEARTBEAT'][1].base_mode&128:raise RuntimeError('already armed; navigation authority refused')
        self.arm_requested=True;self.record(event='ARM_REQUESTED')
        self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,1);self.hold(2,x,y,z,yaw0)
        if not self.state['HEARTBEAT'][1].base_mode&128:raise RuntimeError('arming refused')
        self.phase='takeoff';self.takeoff_to_hover(x,y,z-1.2,yaw0)
        self.previous_yaw=yaw0;self.authority_until=time.monotonic()+sum(g.get('timeout_s',60.) for g,_,_ in targets)+10
        self.phase='navigate'
        self.execute_targets(goals,targets,z-1.2)
        if not self.land():raise RuntimeError('navigation landing/disarm not confirmed')
        self.record(result=self.success_marker,qualification='Independent physics/path evaluation required')
        return 0

    success_marker = 'PASS_PHASE3_NAVIGATION'

    def execute_targets(self,goals,targets,z):
        for index,(g,target,target_heading) in enumerate(targets):
            self.record(event='NAV_GOAL_TARGET',source_sim_s=self.valid().time_boot_ms*.001,
              goal_id=g['goal_id'],index=index,target_map_xy_m=list(target),xy_m=g['xy_m'],frame=goals['frame'])
            self.navigate_goal(index,g,target,target_heading,z)

    def control_dt(self,s):
        """Persistent command timing across goals; never invent a fresh dt."""
        now=time.monotonic();clock=s['clock_sim_s']
        if not math.isfinite(clock):raise RuntimeError('invalid control clock')
        # Do not issue motion against an odometry sample ahead of /clock.
        # The normal cadence watchdog still bounds how long we may wait.
        ahead = s.get('odom_stamp_sim_s',clock)>clock
        if self.control_wall is None:return None if ahead else .04
        wall_dt=now-self.control_wall
        if not 0<=wall_dt<=.2:raise RuntimeError('navigation wall control cadence/reset')
        if self.control_sim is None:raise RuntimeError('missing previous command clock')
        sim_dt=clock-self.control_sim
        if not 0<=sim_dt<=.2:raise RuntimeError('navigation simulation control cadence/reset')
        # PX4 telemetry may arrive before the next ROS /clock snapshot.
        # Wait only for a new observation within the existing cadence budget.
        # Never alter stamps or send motion from a misaligned sample.
        if getattr(getattr(self,'args',None),'mission',False):
            for key,field,scale in (('ESTIMATOR_STATUS','time_usec',1e-6),
                                    ('OPTICAL_FLOW_RAD','time_usec',1e-6),
                                    ('DISTANCE_SENSOR','time_boot_ms',.001)):
                if key in self.state:
                    delta=getattr(self.state[key][1],field)*scale-clock
                    if .05 < delta <= .10:
                        return None
        if ahead or wall_dt<.035 or sim_dt<=0:return None
        return min(wall_dt,sim_dt)

    def braking_segment(self,grid,position,velocity,state,snapshot):
        """Check the predicted stopping segment when a route disappears."""
        from navigation.safety import stopping_distance
        speed=math.hypot(*velocity)
        if speed<=1e-9:
            return
        scale=stopping_distance(speed,self.limits)/speed
        end=tuple(float(x+v*scale) for x,v in zip(position,velocity))
        # A bend cannot substitute for a straight-line braking manoeuvre.
        if not grid.segment_clear(position,end,self.planning_radius):
            self.record(event='BRAKING_SEGMENT_BLOCKED',map_revision=grid.revision)
            return
        result=plan(grid,position,end,self.planning_radius,timeout_s=.02)
        if result.status=='SUCCESS' and len(result.path)==2:
            self.plan_event(result,position,end,state,snapshot=snapshot)
            self.record(event='BRAKING_SEGMENT',map_revision=grid.revision,end=end)

    def navigate_goal(self,index,goal,target,target_heading,z):
        deadline=time.monotonic()+goal.get('timeout_s',60.)
        path=();path_index=1;revision=None;pending=None
        blocked_since=None;settled_since=None;previous_tf=None
        hits=[];overlay=None;blocked_scan=None
        while time.monotonic()<deadline:
            self.valid();s=self.observation(False)
            injection=self.args.output.parent/'fault-injection.json'
            if injection.exists() and not self.fault_recorded:
                self.record(event='FAULT_INJECTED',**json.loads(injection.read_text()));self.fault_recorded=True
            if s.get('ready') is not True:
                self.record(event='NAV_STATE_REJECTED', observation=s)
                raise RuntimeError('navigation live state unhealthy: '+str(s.get('reasons')))
            dt=self.control_dt(s)
            if dt is None:self.pump(.01);continue
            grid=self.current_grid(s)
            position=tuple(s['map_pose'][:2])
            transform=s['map_from_odom']
            rotation=quaternion_matrix_wxyz(transform['quaternion_wxyz'])
            # Solve the horizontal projection with odom vertical velocity
            # fixed at zero. PX4 owns altitude independently in local NED.
            horizontal=rotation[:2,:2]
            odom_from_map_xy=np.linalg.inv(horizontal)
            current_position=self.valid()
            if math.hypot(current_position.x-self.origin[0],current_position.y-self.origin[1])>self.max_extent:
                raise RuntimeError('navigation bounded development extent exceeded')
            translation=np.asarray(transform['translation'])
            current_tf=(rotation,translation)
            correction=False
            if previous_tf is not None:
                prior_rotation,prior_translation=previous_tf
                shift=(rotation-prior_rotation)@s['odom_position']+translation-prior_translation
                relative=rotation@prior_rotation.T
                angle=math.acos(max(-1.,min(1.,(np.trace(relative)-1.)/2.)))
                correction=math.hypot(*shift[:2])>.05 or angle>.05
            previous_tf=current_tf
            if correction:
                self.record(event='MAP_CORRECTION',source_sim_s=s['odom_stamp_sim_s'],transform=s['map_from_odom'])
                path=();settled_since=None
            # Brake first. Once stopped, replan on measured obstacles even
            # when the SLAM motion filter has not emitted another keyframe.
            if (blocked_scan is not None and s['scan_stamp_sim_s'] > blocked_scan
                    and math.hypot(*self.previous_velocity) < 1e-6
                    and math.hypot(*s['odom_velocity'][:2]) < .04):
                # Preserve raw emergency checks on every tick. A single
                # transient stop must not freeze unrelated walls into the map.
                confirmed = (blocking_hits(s,blocked_target,self.limits.reserved_radius_m)
                             if getattr(self.args,'mission',False) else scan_hits(s))
                if confirmed:
                    hits.extend(confirmed)
                    self.record(event='OBSTACLE_SCAN', source_sim_s=s['scan_stamp_sim_s'],
                                map_pose=s['map_pose'], scan=s['scan'])
                    path=();overlay=None
                blocked_scan=None
            snapshot=self.map_snapshot
            if hits:
                if overlay is None or overlay[0]!=grid.revision:
                    updated,layer=add_obstacles(json.loads(self.map_bytes),hits)
                    archive=self.navroot/'maps'/(updated.revision+'.json')
                    if not archive.exists():
                        archive.write_text(json.dumps(layer,allow_nan=False))
                    overlay=(grid.revision,updated,archive)
                _,grid,snapshot=overlay
                s=dict(s,map_revision=grid.revision)
            if pending is not None and pending['future'].done():
                result=pending['future'].result()
                self.plan_event(result,pending['start'],target,pending['state'],snapshot=pending['snapshot'])
                if result.status=='SUCCESS':
                    remaining=(position,*result.path[1:])
                    # Force full validation below before granting motion authority.
                    path=remaining;path_index=1;revision=None
                pending=None
            if path:
                active=min(path_index,len(path)-1)
                if not grid.segment_clear(position,path[active],self.planning_radius):
                    path=();settled_since=None
            # Map updates revalidate the entire remaining route against actual
            # current occupancy. Only valid routes retain control authority.
            if path and revision!=grid.revision:
                if (getattr(self.args,'mission',False) and getattr(self,'confirmed_tags',())
                        and hasattr(self,'clear_revisions') and goal['goal_id'] not in ('return-entry','return-observation')):
                    self.observe_openings(grid)
                remaining=(position,*path[min(path_index,len(path)-1):])
                if all(grid.segment_clear(a,b,self.planning_radius) for a,b in zip(remaining,remaining[1:])):
                    from navigation.planner import PlanResult
                    minimum=min(grid.segment_clearance(a,b) for a,b in zip(remaining,remaining[1:])) if len(remaining)>1 else grid.clearance(*position)
                    result=PlanResult('SUCCESS',tuple(remaining),grid.revision,sum(math.dist(a,b) for a,b in zip(remaining,remaining[1:])),minimum,0,0.,'remaining route revalidated on current live map')
                    self.plan_event(result,position,target,s,revalidated=True,snapshot=snapshot)
                    path=remaining;path_index=1;revision=grid.revision
                else:path=();settled_since=None
            if not path and pending is None:
                # Planning runs independently of the command heartbeat. Cold A*
                # can use its bounded200ms budget without pausing velocity/HOLD.
                pending={'future':self.executor.submit(plan,grid,position,target,self.planning_radius,
                                                       timeout_s=.2,prioritize_progress=getattr(self.args,'mission',False)),
                         'start':position,'state':s,'snapshot':snapshot}
            active=min(path_index,len(path)-1) if path else 0
            # A rolling steering point is never a new mission goal. The
            # original leg remains authoritative for progress and arrival.
            steering_started = time.monotonic()
            steering = None
            if path and getattr(self.args,'mission',False):
                steering = centred_aim(grid,position,path[active],self.planning_radius)
            aim = steering or (path[active] if path else position)
            direction = aim[0]-position[0],aim[1]-position[1]
            clearance=grid.clearance(*position)
            direction_odom=tuple(odom_from_map_xy@direction)
            decision=assess(self.safety_state(s,clearance,direction_odom),self.limits)
            if decision.action=='LAND':
                self.transition('LAND',decision.reason,s)
                raise RuntimeError('navigation safety: '+decision.reason)
            previous_map=tuple(horizontal@self.previous_velocity)
            velocity_map=tuple(s['map_velocity'][:2])
            if not path or decision.action!='GO':
                settled_since=None
                blocked_since=blocked_since or time.monotonic()
                why='NO_SAFE_PATH' if not path else decision.reason
                if why=='LIVE_SCAN_BLOCKS_SEGMENT' and blocked_scan is None:
                    blocked_scan=s['scan_stamp_sim_s']
                    blocked_target=aim
                self.transition('HOLD',why,s)
                desired=(0.,0.);command_yaw=self.previous_yaw
                if time.monotonic()-blocked_since>3:raise RuntimeError('bounded navigation hold: '+why)
                if not path and getattr(self.args,'mission',False):
                    self.braking_segment(grid,position,previous_map,s,snapshot)
            else:
                self.transition('GO',decision.reason,s)
                blocked_since=None
                if steering is not None:
                    from navigation.planner import PlanResult
                    leg = (position,steering,path[active])
                    segments = list(zip(leg,leg[1:]))
                    result = PlanResult('SUCCESS',leg,grid.revision,
                        sum(math.dist(a,b) for a,b in segments),
                        min(grid.segment_clearance(a,b) for a,b in segments),
                        0,time.monotonic()-steering_started,'centred approach to active waypoint')
                    self.plan_event(result,position,path[active],s,revalidated=True,snapshot=snapshot)
                command=follow_path(leg if steering is not None else path,position,velocity_map,previous_map,dt,clearance,
                  limits=self.limits,yaw=s['map_pose'][2],target_yaw=target_heading,path_index=1 if steering is not None else path_index,speed_limit_m_s=decision.speed_limit_m_s)
                if steering is None:
                    path_index=command.path_index
                desired=tuple(odom_from_map_xy@command.velocity_xy)
                # Avoid restarting the yaw ramp at measured heading each
                # tick when PX4 tracks with a delay. Arrival still uses
                # measured heading. The NED slew limit below remains active.
                reference=command.yaw_rad
                if getattr(self.args,'mission',False):
                    reference=mission_heading_reference(s['map_pose'][2],target_heading,
                                                        self.limits.max_yaw_rate_rad_s)
                heading=odom_from_map_xy@[math.cos(reference),math.sin(reference)]
                desired_yaw=wrap(math.pi/2-math.atan2(heading[1],heading[0]))
                error=wrap(desired_yaw-self.previous_yaw)
                command_yaw=wrap(self.previous_yaw+max(-self.limits.max_yaw_rate_rad_s*dt,min(self.limits.max_yaw_rate_rad_s*dt,error)))
                if command.status=='ARRIVED':settled_since=settled_since or time.monotonic()
                else:settled_since=None
            bounded=limit_velocity(self.previous_velocity,desired,dt,self.limits)
            if time.monotonic()-s['wall_monotonic_s']>.2:raise RuntimeError('state expired during control calculation')
            self.send_velocity(bounded,command_yaw,z,s,action=decision.action if path else 'HOLD',reason=decision.reason if path else 'NO_SAFE_PATH')
            if settled_since is not None and time.monotonic()-settled_since>=.5:
                self.record(event='NAV_GOAL_REACHED',goal_id=goal['goal_id'],index=index,source_sim_s=s['odom_stamp_sim_s'],
                  target_map_xy_m=list(target),actual_map_xy_m=list(position),actual_odom_xy_m=s['odom_position'][:2]);return
            # Leave more time for map changes and full route validation.
            self.pump(.025 if getattr(self.args,'mission',False) else .04)
        raise RuntimeError('bounded navigation goal timeout: '+goal['goal_id'])


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ['launch','output','mapping-health','sensor-health','observations','goals']:p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--execute-sitl-navigation',action='store_true',required=True)
    p.add_argument('--mission',action='store_true')
    p.add_argument('--supervisor-pid',type=int)
    p.add_argument('--rescue-demo',action='store_true')
    p.add_argument('--exploration-policy',choices=('frontier','v7'))
    a=p.parse_args()
    owned=a.launch.resolve().parent.parent
    for path in [a.mapping_health,a.sensor_health,a.observations,a.goals,a.output]:
        if not path.resolve().is_relative_to(owned):p.error('all navigation artifacts must belong to same owned run')
    if a.output.exists():p.error('flight evidence must be fresh')
    a.check_only=True;a.maneuvers=None
    pilot_type=NavigationPilot
    if a.exploration_policy:
        # Permit frequent telemetry service while Python evaluates frontiers.
        sys.setswitchinterval(.001)
        from navigation.exploration_pilot import ExplorationPilot
        pilot_type=ExplorationPilot
        if a.rescue_demo:
            from navigation.return_pilot import ReturnPilot
            pilot_type=ReturnPilot
    if a.mission and a.supervisor_pid!=os.getppid():
        p.error('mission requires a live supervisor')
    pilot=pilot_type(a)
    pilot.supervisor_pid=a.supervisor_pid
    pilot.drain_navigation_queue=bool(a.exploration_policy)
    def stop(signum,frame):
        if not pilot.cleaning:raise Abort(signal.Signals(signum).name)
    signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
    result=2
    try:result=pilot.run()
    except (Exception,KeyboardInterrupt) as error:
        pilot.cleaning=True
        def cleanup_record(**record):
            try:pilot.record(**record)
            except Exception:pass  # Logging failure must never suppress LAND.
        cleanup_record(event='ABORT_REQUESTED' if isinstance(error,Abort) else 'FLIGHT_FAILED',reason=str(error))
        landed=None
        if pilot.arm_requested:
            try:pilot.emergency_zero(str(error))
            except Exception as zero_error:cleanup_record(event='ZERO_COMMAND_FAILED',reason=str(zero_error))
            try:landed=pilot.land()
            except Exception as land_error:landed=False;cleanup_record(event='LANDING_VERIFICATION_FAILED',reason=str(land_error))
        cleanup_record(result='ABORT_LANDED' if isinstance(error,Abort) and landed else 'FAIL',reason=str(error),landing_disarm_verified=landed)
        print(str(error));result=130 if isinstance(error,Abort) else 2
    finally:
        pilot.executor.shutdown(wait=True,cancel_futures=True)
        pilot.log.close();pilot.conn.close()
    return result

if __name__=='__main__':raise SystemExit(main())
