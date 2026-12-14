#!/usr/bin/env python3
"""Explicit Phase 2 development pilot: sensor state only, no map or truth inputs.

Only accepts an owned local SITL manifest. Never use on physical hardware.
"""
import argparse
import fcntl
import json
import math
import signal
import struct
import time
from pathlib import Path
from pymavlink import mavutil
from development_interlock import development_target_ned, progress_error


def clean(value):
    if isinstance(value,float) and not math.isfinite(value): return None
    if isinstance(value,dict): return {key:clean(val) for key,val in value.items()}
    if isinstance(value,list): return [clean(val) for val in value]
    return value


def health_error(flags):
    if flags & 47 != 47: return 'attitude, local velocity/relative position or height invalid'
    if not flags & 256: return 'no horizontal sensor aiding'
    if flags & 512: return 'forbidden GNSS/global position aiding'
    if flags & (1024|2048): return 'estimator innovation or accelerometer fault'
    return None


class Abort(Exception): pass


class Pilot:
    def __init__(self,args):
        # Shared by Phase2 and Phase3 developer adapters. MAVLink UDP reuse alone
        # is not authority arbitration; refuse a second local controller.
        self._control_lock=(Path(__file__).resolve().parents[1]/'.cache/flight-authority.lock').open('a+')
        try:fcntl.flock(self._control_lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except OSError:
            self._control_lock.close()
            raise RuntimeError('another flight adapter owns control authority')
        self.args=args; self.state={}; self.start=time.monotonic();self.last_heartbeat=0;self.phase='preflight';self.cleaning=False
        args.output.mkdir(parents=True,exist_ok=False)
        self.log=(args.output/'mavlink.jsonl').open('w')
        self.conn=mavutil.mavlink_connection('udpin:127.0.0.1:14540',source_system=245)
        self.params={};self.quality=[]
        self.arm_requested=False

    def record(self,**record):
        battery=self.state.get('SYS_STATUS')
        if battery and time.monotonic()-battery[0]<3 and 0 <= battery[1].battery_remaining <= 100:
            record['battery_percent']=int(battery[1].battery_remaining)
        self.log.write(json.dumps(clean({'wall_elapsed':time.monotonic()-self.start,'wall_monotonic_s':time.monotonic(),'phase':self.phase,**record}),allow_nan=False)+'\n');self.log.flush()

    def pump(self,seconds):
        deadline=time.monotonic()+seconds
        # A planner can yield the interpreter with a batch of MAVLink
        # samples already queued. Drain a bounded tail without waiting for
        # another datagram. Preserve source timestamps and freshness gates.
        tail=64 if getattr(self,'drain_navigation_queue',False) else 0
        while True:
            now=time.monotonic()
            remaining=deadline-now
            if remaining<=0:
                if not tail or now-deadline>=.008:
                    break
                tail-=1
            if now-self.last_heartbeat>.5:
                self.conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,mavutil.mavlink.MAV_AUTOPILOT_INVALID,0,0,0);self.last_heartbeat=now
                # Pinned PX4 HEARTBEAT stream is fixed at1Hz. Request an actual
                # firmware response too: preserve the1.5s wall watchdog even
                # when simulator/GUI startup runs slower than real time.
                # Reconcile with subclass: skip redundant polling if subclass already polls.
                if not hasattr(self,'last_heartbeat_poll') or now-getattr(self,'last_heartbeat_poll',0)>.5:
                    self.command(mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,0)
                    self.record(event='HEARTBEAT_REQUEST',message_id=0)
            if remaining>0:
                message=self.conn.recv_match(blocking=True,timeout=min(.025,remaining))
            else:
                message=self.conn.recv_match(blocking=False)
                if message is None:
                    break
            if not message or message.get_srcSystem()!=1 or message.get_srcComponent()!=1:continue
            kind=message.get_type();self.state[kind]=(time.monotonic(),message)
            if kind in ['HEARTBEAT','LOCAL_POSITION_NED','ATTITUDE','ESTIMATOR_STATUS','OPTICAL_FLOW_RAD','DISTANCE_SENSOR','EXTENDED_SYS_STATE','STATUSTEXT','COMMAND_ACK']:
                self.record(message=message.to_dict())
            if kind=='OPTICAL_FLOW_RAD':self.quality.append(message.quality)
            if kind=='PARAM_VALUE':
                key=message.param_id
                value=message.param_value
                if message.param_type==mavutil.mavlink.MAV_PARAM_TYPE_INT32:value=struct.unpack('<i',struct.pack('<f',value))[0]
                self.params[key]=value

    def command(self,number,*values):
        self.conn.mav.command_long_send(1,1,number,0,*(list(values)+[0]*(7-len(values))))

    def valid(self):
        now=time.monotonic()
        for name in ['LOCAL_POSITION_NED','ATTITUDE','ESTIMATOR_STATUS','OPTICAL_FLOW_RAD','DISTANCE_SENSOR']:
            if name not in self.state or now-self.state[name][0]>.75:raise RuntimeError(name+' missing/stale')
        error=health_error(self.state['ESTIMATOR_STATUS'][1].flags)
        if error:raise RuntimeError(error)
        pos=self.state['LOCAL_POSITION_NED'][1]
        if not all(math.isfinite(getattr(pos,key)) for key in ['x','y','z','vx','vy','vz']):raise RuntimeError('nonfinite state')
        attitude=self.state['ATTITUDE'][1]
        if not all(math.isfinite(getattr(attitude,key)) for key in ['roll','pitch','yaw','rollspeed','pitchspeed','yawspeed']):raise RuntimeError('nonfinite attitude/rates')
        flow=self.state['OPTICAL_FLOW_RAD'][1]
        if not all(math.isfinite(getattr(flow,key)) for key in ['integrated_x','integrated_y','integrated_xgyro','integrated_ygyro','integrated_zgyro']):raise RuntimeError('nonfinite optical flow')
        if not 0<flow.integration_time_us<=200000:raise RuntimeError('invalid optical flow integration interval')
        distance=self.state['DISTANCE_SENSOR'][1]
        if not 0<distance.min_distance<=distance.current_distance<=distance.max_distance or distance.max_distance<=distance.min_distance:raise RuntimeError('downward range outside physical sensor limits')
        heartbeat=self.state.get('HEARTBEAT')
        if not heartbeat or now-heartbeat[0]>1.5:raise RuntimeError('PX4 heartbeat missing/stale')
        # Quality is not fabricated when poor: low-quality persistent flow inhibits progression.
        recent=self.quality[-20:]
        if sum(q>=100 for q in recent)<3:raise RuntimeError('insufficient recent usable optical flow')
        if self.state['DISTANCE_SENSOR'][1].orientation!=25:raise RuntimeError('range not physically downward')
        return pos

    def hold(self,seconds,x,y,z,yaw):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            pos=self.valid()
            if self.phase=='prestream' or self.phase.startswith('maneuver_'):
                error=progress_error(self.args.mapping_health,self.args.sensor_health)
                if error:raise RuntimeError('XY progress interlock: '+error)
            if math.hypot(pos.x-self.origin[0],pos.y-self.origin[1])>self.max_extent or -(pos.z-self.origin[2])>1.8:
                raise RuntimeError('development flight envelope exceeded')
            self.conn.mav.set_position_target_local_ned_send(int((time.monotonic()-self.start)*1000),1,1,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,0b100111111000,x,y,z,0,0,0,0,0,0,yaw,0)
            self.pump(.05)

    def wait_for_prearm_mapping(self,timeout=15.,stable_seconds=1.):
        """Ground-flow profile: never arm to recover an already failed map."""
        deadline=time.monotonic()+timeout;ready_since=None;error='not ready'
        while time.monotonic()<deadline:
            self.pump(.1)
            self.valid()
            error=progress_error(self.args.mapping_health,self.args.sensor_health)
            ready_since=(ready_since or time.monotonic()) if not error else None
            if ready_since is not None and time.monotonic()-ready_since>=stable_seconds:
                self.record(event='PREARM_MAPPING_READY',stable_ready_s=time.monotonic()-ready_since)
                return
        raise RuntimeError('bounded prearm mapping gate failed: '+str(error))

    def land(self):
        self.phase='land';self.command(mavutil.mavlink.MAV_CMD_NAV_LAND)
        # Lockstep can progress at less than half wall speed. Keep the
        # simulator alive to observe both real landed and disarmed events.
        deadline=time.monotonic()+(50 if getattr(self.args,'mission',False) else 25)
        while time.monotonic()<deadline:
            self.pump(.25)
            hb=self.state.get('HEARTBEAT');ground=self.state.get('EXTENDED_SYS_STATE')
            if hb and ground and time.monotonic()-hb[0]<1.5 and time.monotonic()-ground[0]<1.5:
                if not hb[1].base_mode&128 and ground[1].landed_state==1:return True
        return False

    def run(self):
        manifest=json.loads(self.args.launch.read_text())
        if manifest.get('profile')!='gps_denied' or manifest.get('ros_domain')!=72:raise RuntimeError('not an owned Phase2 noGNSS manifest')
        command=manifest['commands'][-1];pid=manifest['pids'][-1]
        proc=Path('/proc')/str(pid)
        if proc.joinpath('cmdline').read_bytes().decode().split('\0')[:len(command)]!=command:raise RuntimeError('SITL PID command mismatch')
        if proc.joinpath('exe').resolve()!=Path(command[0]).resolve() or not command[0].endswith('/.cache/PX4-Autopilot/build/px4_sitl_default/bin/px4'):raise RuntimeError('not source-built local SITL')
        self.pump(10)
        if 'HEARTBEAT' not in self.state or self.state['HEARTBEAT'][1].autopilot!=12:raise RuntimeError('no PX4 heartbeat')
        if self.state['HEARTBEAT'][1].base_mode&128:raise RuntimeError('already armed; refusing takeover')
        for message_id in [32,30,230,106,132,245]:self.command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,message_id,50000)
        expected={'SYS_HAS_GPS':0,'EKF2_GPS_CTRL':0,'EKF2_EV_CTRL':0,'EKF2_AGP_CTRL':0,'EKF2_OF_CTRL':1,'EKF2_RNG_CTRL':2,'UXRCE_DDS_SYNCT':0}
        for name in ['SIM_GPS_USED','EKF2_HGT_REF','EKF2_OF_QMIN','EKF2_OF_QMIN_GND','EKF2_MIN_RNG','EKF2_OF_POS_X','EKF2_OF_POS_Z','EKF2_RNG_POS_Z']:
            expected[name]=manifest['effective_px4_parameters'][name]
        for name in ('EKF2_HEAD_NOISE','EKF2_OF_N_MIN'):
            if name in manifest['effective_px4_parameters']:
                expected[name]=manifest['effective_px4_parameters'][name]
        for name in expected:self.conn.mav.param_request_read_send(1,1,name.encode(),-1)
        self.pump(5)
        wrong={key:{'expected':value,'actual':self.params.get(key)} for key,value in expected.items() if self.params.get(key) is None or not math.isclose(self.params[key],value,rel_tol=1e-5,abs_tol=1e-6)}
        self.record(parameter_verification={'pass':not wrong,'actual':{k:self.params.get(k) for k in expected},'errors':wrong})
        if wrong:raise RuntimeError('noGNSS actual parameter verification failed')
        # Startup convergence is bounded; never arm on fake position or turn a
        # temporary missing sample into a permanent startup race.
        deadline=time.monotonic()+30;valid_since=None;last_error='not ready'
        while time.monotonic()<deadline:
            self.pump(.1)
            try:
                pos=self.valid()
                valid_since=valid_since or time.monotonic()
                if time.monotonic()-valid_since>=1:break
            except RuntimeError as error:
                last_error=str(error);valid_since=None
        else:raise RuntimeError('bounded preflight readiness failed: '+last_error)
        self.record(event='PREFLIGHT_READY',stable_valid_state_s=time.monotonic()-valid_since)
        self.origin=(pos.x,pos.y,pos.z);yaw0=self.state['ATTITUDE'][1].yaw
        if abs(pos.z)>.6:raise RuntimeError('not on provisional launch plane')
        if self.args.check_only:self.record(result='PASS_NO_GNSS_PREFLIGHT');return 0
        self.max_extent=1.2
        maneuver_frame='odom_enu'
        maneuvers=[{'enu_offset_m':[.4,0],'yaw_offset_rad':0,'dwell_s':7},{'enu_offset_m':[.4,0],'yaw_offset_rad':.5,'dwell_s':5}]
        if self.args.maneuvers:
            plan=json.loads(self.args.maneuvers.read_text())
            if plan.get('purpose')!='development_mapping_test':raise RuntimeError('maneuvers must be explicit development-only test instructions')
            maneuver_frame=plan.get('frame','odom_enu')
            maneuvers=plan['maneuvers'];self.max_extent=float(plan.get('max_displacement_m',8))
            if not .1<=self.max_extent<=12 or not 1<=len(maneuvers)<=50:raise ValueError('unbounded development maneuver plan')
        # Validate the frozen sensor calibration and frame before arming.
        development_target_ned([0,0],self.origin,yaw0,maneuver_frame)
        for item in maneuvers:
            xy=item['enu_offset_m'];dwell=item['dwell_s'];yaw=item.get('yaw_offset_rad',0)
            if len(xy)!=2 or not all(math.isfinite(v) for v in [*xy,dwell,yaw]) or not 1<=dwell<=40 or math.hypot(*xy)>self.max_extent-.1:raise ValueError('invalid bounded maneuver')
        limits={'MPC_XY_VEL_MAX':.3,'MPC_ACC_HOR':.3,'MPC_Z_VEL_MAX_UP':.3,'MPC_Z_VEL_MAX_DN':.3}
        for name,value in limits.items():
            self.conn.mav.param_set_send(1,1,name.encode(),value,mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        self.pump(.5)
        for name in limits:
            self.params.pop(name,None)
            self.conn.mav.param_request_read_send(1,1,name.encode(),-1)
        self.pump(1)
        verified=all(name in self.params and math.isclose(self.params[name],value,abs_tol=1e-5) for name,value in limits.items())
        self.record(flight_limit_verification={'pass':verified,'actual':{name:self.params.get(name) for name in limits}})
        if not verified:raise RuntimeError('PX4 development flight limits were not confirmed')
        self.wait_for_prearm_mapping()
        # Freeze the latest initial reference only AFTER source/map convergence.
        # A reset during startup must not leave targets tied to an older origin.
        pos=self.valid();self.origin=(pos.x,pos.y,pos.z);yaw0=self.state['ATTITUDE'][1].yaw
        if self.state['HEARTBEAT'][1].base_mode&128:raise RuntimeError('armed before test authority; refusing takeover')
        if abs(pos.z)>.6:raise RuntimeError('not on provisional launch plane after convergence')
        targets=[development_target_ned(item['enu_offset_m'],self.origin,yaw0,maneuver_frame) for item in maneuvers]
        self.record(event='MANEUVER_FRAME_CALIBRATION',frame=maneuver_frame,
                    origin_ned_m=list(self.origin),initial_sensor_yaw_ned_rad=yaw0,
                    source_position_time_boot_ms=pos.time_boot_ms,
                    source_attitude_time_boot_ms=self.state['ATTITUDE'][1].time_boot_ms,
                    calibration_source='Converged prearm PX4 LOCAL_POSITION_NED and ATTITUDE only; no map feedback',
                    yaw_offset_convention='PX4 NED yaw offset, positive clockwise; unchanged')
        x,y,z=self.origin
        self.phase='prestream';self.hold(3,x,y,z,yaw0)
        self.command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,1,6);self.pump(.3)
        self.valid()
        error=progress_error(self.args.mapping_health,self.args.sensor_health)
        if error:raise RuntimeError('prearm mapping interlock: '+error)
        self.arm_requested=True
        self.record(event='ARM_REQUESTED')
        self.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,1);self.hold(2,x,y,z,yaw0)
        if not self.state['HEARTBEAT'][1].base_mode&128:raise RuntimeError('PX4 refused arming')
        self.phase='takeoff';self.hold(25,x,y,z-1.2,yaw0)
        if abs(self.valid().z-(z-1.2))>.25:raise RuntimeError('takeoff height not acquired')
        self.phase='hover';self.hold(5,x,y,z-1.2,yaw0)
        self.phase='mapping_gate';deadline=time.monotonic()+15;ready_since=None
        while time.monotonic()<deadline:
            error=progress_error(self.args.mapping_health,self.args.sensor_health)
            ready_since=(ready_since or time.monotonic()) if not error else None
            if ready_since is not None and time.monotonic()-ready_since>=1:break
            self.hold(.1,x,y,z-1.2,yaw0)
        else:raise RuntimeError('bounded mapping progress gate failed: '+str(error))
        self.record(event='XY_PROGRESS_AUTHORIZED',mapping_health=str(self.args.mapping_health),sensor_health=str(self.args.sensor_health))
        for index,(item,target) in enumerate(zip(maneuvers,targets)):
            self.phase='maneuver_'+str(index)
            # Explicit test-frame calibration is fixed at launch, including
            # after yaw maneuvers. No SLAM correction enters these setpoints.
            tx,ty,tz=target;heading=yaw0+item.get('yaw_offset_rad',0)
            self.record(event='MANEUVER_TARGET',index=index,frame=maneuver_frame,
                        enu_offset_m=item['enu_offset_m'],initial_sensor_yaw_ned_rad=yaw0,
                        target_ned_m=[tx,ty,tz-1.2],target_yaw_ned_rad=heading)
            self.hold(item['dwell_s'],tx,ty,tz-1.2,heading)
            pos=self.valid()
            if math.hypot(pos.x-tx,pos.y-ty)>.3:raise RuntimeError('test target not reached')
            self.record(event='MANEUVER_COMPLETED',index=index,source_sim_s=pos.time_boot_ms*.001,
                        enu_offset_m=item['enu_offset_m'],position_ned_m=[pos.x,pos.y,pos.z],
                        frame=maneuver_frame,target_ned_m=[tx,ty,tz-1.2],
                        initial_sensor_yaw_ned_rad=yaw0)
        if not self.land():raise RuntimeError('landing/disarm not confirmed')
        self.record(result='PASS_GPS_DENIED_DEVELOPMENT_FLIGHT',qualification='PX4 sensor state; independent physical/map validation required')
        return 0


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--launch',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--maneuvers',type=Path)
    parser.add_argument('--mapping-health',type=Path);parser.add_argument('--sensor-health',type=Path)
    group=parser.add_mutually_exclusive_group(required=True);group.add_argument('--check-only',action='store_true');group.add_argument('--execute-sitl-flight',action='store_true');args=parser.parse_args()
    if args.execute_sitl_flight:
        if not args.mapping_health or not args.sensor_health:parser.error('flight requires owned mapping and sensor health interlocks')
        owned=args.launch.resolve().parent.parent
        for path in [args.mapping_health,args.sensor_health]:
            if not path.resolve().is_relative_to(owned):parser.error('health interlocks must belong to the same owned run')
    if args.output.exists():parser.error('use a fresh flight evidence directory')
    pilot=Pilot(args)
    def stop(signum,frame):
        if not pilot.cleaning:raise Abort(signal.Signals(signum).name)
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    result=2
    try:result=pilot.run()
    except (Exception,KeyboardInterrupt) as error:
        pilot.cleaning=True;pilot.record(event='ABORT_REQUESTED' if isinstance(error,Abort) else 'FLIGHT_FAILED',reason=str(error))
        armed=pilot.state.get('HEARTBEAT') and pilot.state['HEARTBEAT'][1].base_mode&128
        landed=None
        if armed or pilot.arm_requested:
            # An accepted arm request can precede the next heartbeat. Treat
            # that interval as possibly armed; never skip landing on stale HB.
            try:landed=pilot.land()
            except Exception as landing_error:
                landed=False
                pilot.record(event='LANDING_VERIFICATION_FAILED',reason=str(landing_error))
        pilot.record(result='ABORT_LANDED' if isinstance(error,Abort) and landed else 'FAIL',reason=str(error),landing_disarm_verified=landed)
        print(str(error));result=130 if isinstance(error,Abort) else 2
    finally:pilot.log.close();pilot.conn.close()
    return result


if __name__=='__main__':raise SystemExit(main())
