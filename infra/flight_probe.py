#!/usr/bin/env python3
"""Bounded development-only PX4 SITL flight, sensor-estimated local state only.
Never use on physical hardware. Requires explicit CLI flag and loopback UDP source.
"""
import argparse,json,math,time,sys,struct,signal
from pathlib import Path
from pymavlink import mavutil
from flight_health import estimator_health_error
p=argparse.ArgumentParser(description=__doc__);mode=p.add_mutually_exclusive_group(required=True);mode.add_argument('--execute-sitl-flight',action='store_true');mode.add_argument('--check-only',action='store_true');p.add_argument('--launch',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
a.output.mkdir(parents=True,exist_ok=True); log=open(a.output/'mavlink.jsonl','w');conn=mavutil.mavlink_connection('udpin:127.0.0.1:14540',source_system=245)
state={};last_heartbeat=0;start=time.monotonic();phase='connect';abort_cleanup=False
class OperatorAbort(Exception):
 def __init__(self,signum):
  self.signum=signum
  super().__init__('operator abort '+signal.Signals(signum).name)
def on_operator_abort(signum,frame):
 if not abort_cleanup:raise OperatorAbort(signum)
def record(obj):log.write(json.dumps(dict(wall_elapsed=time.monotonic()-start,phase=phase,**obj))+'\n');log.flush()
def pump(duration):
 global last_heartbeat
 deadline=time.monotonic()+duration
 while time.monotonic()<deadline:
  if time.monotonic()-last_heartbeat>.5:
   conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,mavutil.mavlink.MAV_AUTOPILOT_INVALID,0,0,0);last_heartbeat=time.monotonic()
  m=conn.recv_match(blocking=True,timeout=.05)
  if m and m.get_srcSystem()==1 and m.get_srcComponent()==1:
   typ=m.get_type();state[typ]=(time.monotonic(),m)
   if typ in ['HEARTBEAT','LOCAL_POSITION_NED','ATTITUDE','COMMAND_ACK','STATUSTEXT','EXTENDED_SYS_STATE','SYS_STATUS','ESTIMATOR_STATUS']:record({'message':m.to_dict()})
def command(cmd,*params):
 conn.mav.command_long_send(conn.target_system,conn.target_component,cmd,0,*(list(params)+[0]*(7-len(params))))
def setpoint(x,y,z,yaw):
 conn.mav.set_position_target_local_ned_send(int((time.monotonic()-start)*1000),conn.target_system,conn.target_component,mavutil.mavlink.MAV_FRAME_LOCAL_NED,0b100111111000,x,y,z,0,0,0,0,0,0,yaw,0)
def fly_for(seconds,x,y,z,yaw):
 deadline=time.monotonic()+seconds
 while time.monotonic()<deadline:
  now=time.monotonic()
  for required in ['LOCAL_POSITION_NED','ESTIMATOR_STATUS','ATTITUDE']:
   if required not in state or now-state[required][0]>.75:raise RuntimeError('PX4 '+required+' missing/stale; land requested')
  health_error=estimator_health_error(state['ESTIMATOR_STATUS'][1].flags)
  if health_error:raise RuntimeError(health_error+'; land requested')
  pos=state['LOCAL_POSITION_NED'][1]
  if not all(math.isfinite(getattr(pos,k)) for k in ['x','y','z','vx','vy','vz']) or not math.isfinite(state['ATTITUDE'][1].yaw):raise RuntimeError('PX4 local state nonfinite; land requested')
  if math.hypot(pos.x-x0,pos.y-y0)>1.2 or -pos.z>2.0:raise RuntimeError('test envelope exceeded; land requested')
  setpoint(x,y,z,yaw);pump(.05)
def land_and_verify(timeout=20):
 command(mavutil.mavlink.MAV_CMD_NAV_LAND)
 deadline=time.monotonic()+timeout
 while time.monotonic()<deadline:
  pump(.25)
  if 'HEARTBEAT' in state and 'EXTENDED_SYS_STATE' in state:
   fresh=time.monotonic()-state['HEARTBEAT'][0]<1.5 and time.monotonic()-state['EXTENDED_SYS_STATE'][0]<1.5
   disarmed=not state['HEARTBEAT'][1].base_mode&mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
   if fresh and disarmed and state['EXTENDED_SYS_STATE'][1].landed_state==1:return True
 return False
signal.signal(signal.SIGINT,on_operator_abort)
signal.signal(signal.SIGTERM,on_operator_abort)
try:
 pump(15)
 if 'HEARTBEAT' not in state:raise RuntimeError('no PX4 heartbeat')
 hb=state['HEARTBEAT'][1]
 conn.target_system=1;conn.target_component=1
 if hb.autopilot!=mavutil.mavlink.MAV_AUTOPILOT_PX4:raise RuntimeError('not PX4')
 if hb.base_mode&mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:raise RuntimeError('vehicle already armed; refusing takeover')
 # Require SITL-specific simulated sensor device IDs via vehicle identity is not enough:
 # this probe also requires an owned PX4/Gazebo launch on the local machine.
 launch=json.loads(a.launch.read_text())
 if not launch['partition'].startswith('drona_phase1_'):raise RuntimeError('not a DRONA launch partition')
 px4_cmd=launch['commands'][-1];pid=launch['pids'][-1]
 actual=Path(f'/proc/{pid}/cmdline').read_bytes().decode().split('\0')
 if actual[:len(px4_cmd)]!=px4_cmd:raise RuntimeError('owned PX4 PID command mismatch')
 if Path(f'/proc/{pid}/exe').resolve()!=Path(px4_cmd[0]).resolve():raise RuntimeError('owned PX4 PID executable mismatch')
 if not px4_cmd[0].endswith('/.cache/PX4-Autopilot/build/px4_sitl_default/bin/px4'):raise RuntimeError('not pinned local SITL binary')
 if launch.get('ros_domain')!=71:raise RuntimeError('not Phase1 launch')
 command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,32,50000);command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,30,50000);command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,230,100000);pump(3)
 if 'ESTIMATOR_STATUS' not in state:raise RuntimeError('no estimator health telemetry')
 if 'GNSS-assisted' not in launch.get('development_baseline',''):raise RuntimeError('flight probe requires explicit Phase1 GNSS development baseline')
 health_error=estimator_health_error(state['ESTIMATOR_STATUS'][1].flags)
 if health_error:raise RuntimeError(health_error)
 if 'LOCAL_POSITION_NED' not in state:raise RuntimeError('no PX4 local position')
 pos=state['LOCAL_POSITION_NED'][1];x0,y0,z0=pos.x,pos.y,pos.z
 if 'ATTITUDE' not in state or time.monotonic()-state['ATTITUDE'][0]>.75:raise RuntimeError('PX4 initial attitude missing/stale')
 yaw0=state['ATTITUDE'][1].yaw
 if not math.isfinite(yaw0):raise RuntimeError('PX4 initial heading invalid')
 if abs(z0)>.5:raise RuntimeError('not on launch plane')
 if a.check_only:
  record({'result':'PASS_ESTIMATOR_PREFLIGHT','limitations':'Readiness only; no flight commanded'})
  sys.exit(0)
 conn.mav.param_set_send(conn.target_system,conn.target_component,b'COM_RC_IN_MODE',struct.unpack('<f',struct.pack('<i',4))[0],mavutil.mavlink.MAV_PARAM_TYPE_INT32)
 conn.mav.param_set_send(conn.target_system,conn.target_component,b'COM_RCL_EXCEPT',struct.unpack('<f',struct.pack('<i',4))[0],mavutil.mavlink.MAV_PARAM_TYPE_INT32)
 for name,value in [('MPC_XY_VEL_MAX',.5),('MPC_ACC_HOR',.3),('MPC_Z_VEL_MAX_UP',.3),('MPC_Z_VEL_MAX_DN',.3)]:
  conn.mav.param_set_send(conn.target_system,conn.target_component,name.encode(),value,mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
 pump(.5)
 phase='prestream';fly_for(3,x0,y0,z0,yaw0)
 command(mavutil.mavlink.MAV_CMD_DO_SET_MODE,1,6);pump(.3)
 command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,1);fly_for(2,x0,y0,z0,yaw0)
 if not state['HEARTBEAT'][1].base_mode&mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:raise RuntimeError('arming denied')
 phase='takeoff_hover';fly_for(25,x0,y0,z0-1.2,yaw0)
 pos=state['LOCAL_POSITION_NED'][1]
 if abs(pos.z-(z0-1.2))>.25:raise RuntimeError('hover altitude not reached')
 phase='hover_hold';fly_for(5,x0,y0,z0-1.2,yaw0)
 phase='translate';fly_for(5,x0+.4,y0,z0-1.2,yaw0)
 pos=state['LOCAL_POSITION_NED'][1]
 if pos.x-x0<.2:raise RuntimeError('bounded translation not observed')
 phase='yaw';fly_for(5,x0+.4,y0,z0-1.2,yaw0+.5)
 if 'ATTITUDE' not in state or abs(math.atan2(math.sin(state['ATTITUDE'][1].yaw-yaw0-.5),math.cos(state['ATTITUDE'][1].yaw-yaw0-.5)))>.2:raise RuntimeError('yaw change not observed')
 phase='land';command(mavutil.mavlink.MAV_CMD_NAV_LAND);pump(15)
 if state['HEARTBEAT'][1].base_mode&mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:raise RuntimeError('landing/disarm not observed')
 record({'result':'PASS_PX4_FLIGHT_SEQUENCE','limitations':'No truth comparison or sensor acceptance inferred'})
except Exception as e:
 abort_cleanup=True
 was_abort=isinstance(e,OperatorAbort)
 phase='operator_abort' if was_abort else 'failure_land'
 record({'event':'ABORT_REQUESTED' if was_abort else 'FLIGHT_FAILED','reason':str(e)})
 landed=None
 if 'HEARTBEAT' in state and state['HEARTBEAT'][1].base_mode&mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
  landed=land_and_verify(20)
 elif 'HEARTBEAT' in state:
  landed=not state['HEARTBEAT'][1].base_mode&mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
 result=('ABORT_LANDED' if landed else 'ABORT_LANDING_UNCONFIRMED') if was_abort else 'FAIL'
 record({'result':result,'reason':str(e),'landing_disarm_verified':landed})
 print(str(e),file=sys.stderr);sys.exit(128+e.signum if was_abort else 2)
finally:log.close();conn.close()
