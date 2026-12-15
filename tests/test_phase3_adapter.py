"""Non-controlling adapter fixtures in its real private MAVLink interpreter.

No connection or live simulator is created. These check frame/mask, source-time,
scan-braking and cleanup behavior; physical flight remains an integration gate.
"""
import json
from pathlib import Path
import subprocess
import unittest

ROOT=Path(__file__).resolve().parents[1]
PYTHON=ROOT/'.cache/px4-venv/bin/python'
FIXTURE=r'''
import json, math, sys, tempfile, time
from pathlib import Path
from types import SimpleNamespace as N
from unittest.mock import patch
import navigation.pilot as m
from navigation.safety import Limits,assess
case=sys.argv[1]
records=[];calls=[]
p=m.NavigationPilot.__new__(m.NavigationPilot)
p.record=lambda **r:records.append(r)
p.limits=Limits();p.previous_velocity=(0.,0.);p.previous_yaw=math.pi/2
p.origin=(0.,0.,0.);p.authority_until=100.15;p.arm_requested=True
p.control_wall=None;p.control_sim=None
class CompleteExecutor:
 def submit(self,fn,*a,**k):
  result=fn(*a,**k)
  return N(done=lambda:True,result=lambda:result)
 def shutdown(self,**k):pass
p.executor=CompleteExecutor();p.map_snapshot=Path('/fixture-map.json')
p.state={'LOCAL_POSITION_NED':(100.,N(time_boot_ms=10000,x=0.,y=0.,z=-1.2)),
    'ATTITUDE':(100.,N(roll=0.,pitch=0.,yaw=math.pi/2))}
p.valid=lambda:p.state['LOCAL_POSITION_NED'][1]
p.conn=N(mav=N(set_position_target_local_ned_send=lambda *a:calls.append(a)))
s={'clock_sim_s':10.,'wall_monotonic_s':100.,'odom_stamp_sim_s':10.,
   'map_revision':'a','map_pose':[0.,0.,0.],'odom_position':[0.,0.,-1.2],
   'odom_velocity':[.3,0.,0.],'odom_yaw':0.,'ready':True,
   'map_from_odom':{'yaw':0.,'translation':[0.,0.,0.],'quaternion_wxyz':[1.,0.,0.,0.]},
   'map_velocity':[0.,0.,0.],
   'pose_covariance':[.01 if i in [0,7,14,21,28,35] else 0. for i in range(36)]}
for name in ('odom','map','tf','scan','health'):
 s[name+'_stamp_sim_s']=10.;s[name+'_receipt_wall_s']=100.
with patch.object(m.mavutil,'mavlink_connection',side_effect=AssertionError('fixture must never connect')):
 if case=='stop-plan':
  p.planning_radius=.463
  p.plan_event=lambda result,*a,**kw:records.append(dict(event='plan',result=result))
  p.args=N(mission=True)
  grid=m.Grid(width=40,height=40,resolution=.05,origin_x=0,origin_y=0,origin_yaw=0,
              data=[0]*1600,revision='test')
  assert p.control_dt(dict(clock_sim_s=5.,odom_stamp_sim_s=5.001)) is None
  assert p.control_dt(dict(clock_sim_s=5.,odom_stamp_sim_s=5.))==.04
  p.control_wall=99.95;p.control_sim=4.95
  p.state['ESTIMATOR_STATUS']=(100.,N(time_usec=5063000))
  with patch.object(m.time,'monotonic',return_value=100.):
   assert p.control_dt(dict(clock_sim_s=5.)) is None
   assert p.control_dt(dict(clock_sim_s=5.07)) is not None
  p.braking_segment(grid,(1.,1.),(.3,0.),{},None)
  assert records[0]['event']=='plan'
  assert math.isclose(records[0]['result'].path[-1][0],1.21)
  p.braking_segment(grid,(1.5,1.),(.3,0.),{},None)
  assert records[-1]['event']=='BRAKING_SEGMENT_BLOCKED'
  assert sum(r['event']=='plan' for r in records)==1
  print(json.dumps({'pass':True}))
 elif case=='lost-supervisor':
  p.supervisor_pid=123
  p.phase='navigate'
  p.cleaning=False
  with patch.object(m.os,'getppid',return_value=124):
   try:p.pump(.01)
   except m.Abort as e:assert 'supervisor' in str(e)
   else:raise AssertionError('orphaned pilot')
   p.phase='land'
   p.last_heartbeat_poll=m.time.monotonic()
   with patch.object(m.Pilot,'pump') as pump:
    p.pump(.01)
    pump.assert_called_once()
  print(json.dumps({'pass':True}))
 elif case=='slot':
  with tempfile.TemporaryDirectory() as tmp:
   root=Path(tmp)
   p.grid=None
   p.args=N(observations=root)
   p.navroot=root
   (root/'maps').mkdir()
   data=dict(frame_id='map',width=1,height=1,resolution=.05,
             origin=dict(position=[0,0,0],quaternion_xyzw=[0,0,0,1]),data=[0])
   revision=m.Grid.from_snapshot(data).revision
   data['revision']=revision
   (root/'map-0.json').write_text(json.dumps(data))
   data['data']=[100]
   (root/'map-1.json').write_text(json.dumps(data))
   (root/'map.json').write_text(json.dumps(data))
   assert p.current_grid(dict(map_revision=revision,map_slot=0)).data==(0,)
   for slot in (True,1,'../x',-1):
    p.grid=None
    try:p.current_grid(dict(map_revision=revision,map_slot=slot))
    except RuntimeError:pass
    else:raise AssertionError(slot)
  print(json.dumps({'pass':True}))
 elif case=='slow-hover':
  p.args=N(mission=True)
  p.observation=lambda: {}
  for rate,expected in [(.65,True),(0.,False),(-1.,False),(2.,False)]:
   clock=[0.]
   p.hold=lambda *a:clock.__setitem__(0,clock[0]+.1)
   def position():
    stamp=int(rate*clock[0]*1000)
    return N(x=0.,y=0.,z=-1.2 if 16000<=stamp and rate<1 else 0.,vz=0.,time_boot_ms=stamp)
   p.valid=position
   with patch.object(m.time,'monotonic',side_effect=lambda:clock[0]):
    try:p.takeoff_to_hover(0.,0.,-1.2,0.)
    except RuntimeError:assert not expected
    else:assert expected and 25<clock[0]<40 and position().time_boot_ms>=17500
  print(json.dumps({'pass':True}))
 elif case=='queued-flow':
  from collections import deque
  p.quality=[]
  p.last_heartbeat=p.last_heartbeat_poll=100.
  p.drain_navigation_queue=True
  class Flow:
   quality=150
   def __init__(self,stamp):self.time_usec=stamp
   def get_srcSystem(self):return 1
   def get_srcComponent(self):return 1
   def get_type(self):return 'OPTICAL_FLOW_RAD'
   def to_dict(self):return {'time_usec':self.time_usec}
  queue=deque(Flow(i) for i in range(70))
  def receive(blocking):
   assert not blocking
   return queue.popleft() if queue else None
  p.conn=N(recv_match=receive)
  with patch.object(m.time,'monotonic',return_value=100.):
   p.pump(0.)
   assert len(queue)==6
   p.pump(0.)
  assert p.state['OPTICAL_FLOW_RAD'][1].time_usec==69 and len(records)==70
  print(json.dumps({'pass':True}))
 elif case=='camera-stamps':
  from navigation.return_pilot import ReturnPilot
  with tempfile.TemporaryDirectory() as root:
   p.args=N(output=Path(root)/'flight')
   frame=Path(root)/'rescue/current.json'
   frame.parent.mkdir()
   p.observation=lambda:{'clock_sim_s':10.}
   def check(stamp):
    frame.write_text(json.dumps(dict(stamp_sim_s=stamp,tags=[])))
    ReturnPilot.check_camera(p)
   check(9.5)
   check(9.5)
   assert len(records)==1
   for stamp in [9.4,8.9,10.1]:
    try:check(stamp)
    except RuntimeError:pass
    else:raise AssertionError(stamp)
   check(9.8)
   assert len(records)==2
  print(json.dumps({'pass':True}))
 elif case=='mask':
  with patch.object(m.time,'monotonic',return_value=100.):p.send_velocity((.12,-.08),.4,-1.5,s)
  a=calls[0]
  assert a[3]==m.mavutil.mavlink.MAV_FRAME_LOCAL_NED
  assert a[4]==2531,(a[4],a)
  assert a[5:8]==(0,0,-1.5)
  assert a[8:11]==(-.08,.12,0),a
  assert a[14:]==(.4,0),a
  assert records[0]['velocity_odom_enu_mps']==[.12,-.08]
  print(json.dumps({'pass':True,'mask':a[4]}))
 elif case in ('actual-scan','offset-scan','source-times','tilt-scan','blocked-route-scan'):
  p.state.update(OPTICAL_FLOW_RAD=(99.9,N(time_usec=9900000,quality=200)),
    DISTANCE_SENSOR=(99.9,N(time_boot_ms=9900,current_distance=147,min_distance=2,max_distance=400)),
    ESTIMATOR_STATUS=(99.9,N(time_usec=9900000,flags=47|256,vel_ratio=.1)))
  ranges=[4.]*720;ranges[0]=.5
  s['scan']={'mount_xy':[0.,0.],'mount_yaw':0.,'ranges':ranges,'angle_min':0.,
    'angle_increment':2*math.pi/720,'range_min':.02,'range_max':4.}
  if case=='offset-scan':s['scan']['mount_xy']=[.01,0.]
  if case=='tilt-scan':p.state['ATTITUDE'][1].roll=math.pi/4
  if case=='blocked-route-scan':s['odom_velocity']=[.02,0.,0.]
  with patch.object(m.time,'monotonic',return_value=100.):
   if case in ('offset-scan','tilt-scan'):
    try:p.safety_state(s,2.,(0.,1.))
    except RuntimeError as e:assert ('mounting' if case=='offset-scan' else 'tilt') in str(e)
    else:raise AssertionError('offset scan silently accepted')
   else:
    direction=(m.np.float64(.2),m.np.float64(0.)) if case=='blocked-route-scan' else (0.,1.)
    state=p.safety_state(s,2.,direction)
    if case=='actual-scan':
     # Desired motion is north, but actual eastward speed must stop for the east obstacle.
     assert abs(state.scan_distance_m-(.5-p.limits.reserved_radius_m))<1e-12
     assert assess(state).action=='HOLD'
     assert assess(state).reason=='STOPPING_CLEARANCE'
    elif case=='blocked-route-scan':
     assert state.route_scan_blocked is True
     assert assess(state).reason=='LIVE_SCAN_BLOCKS_SEGMENT'
    else:
     for name in ['flow','range','innovation']:
      assert state.samples[name].sim_s==9.9,(name,state.samples[name])
      assert state.samples[name].wall_s==99.9
  print(json.dumps({'pass':True}))
 elif case in ('map-odom-rotation','tilted-map-odom-rotation'):
  class StopFixture(Exception):pass
  class Grid:
   revision='a'
   def segment_clear(self,*a):return True
   def segment_clearance(self,*a):return 2.
   def clearance(self,*a):return 2.
  s['map_pose']=[0.,0.,math.pi/2];s['map_from_odom']['yaw']=math.pi/2
  pitch=.16 if case=='tilted-map-odom-rotation' else 0.
  ch,sh=math.cos(math.pi/4),math.sin(math.pi/4)
  cp,sp=math.cos(pitch/2),math.sin(pitch/2)
  s['map_from_odom']['quaternion_wxyz']=[ch*cp,-sh*sp,ch*sp,sh*cp]
  s['odom_velocity']=[0.,0.,0.]
  p.max_extent=8.;p.planning_radius=.46;p.fault_recorded=False
  clock=N(value=100.)
  def observation(*a):
   s['wall_monotonic_s']=clock.value;s['clock_sim_s']=10.+clock.value-100.
   s['odom_stamp_sim_s']=s['clock_sim_s']
   return s
  p.observation=observation;p.current_grid=lambda *a:Grid()
  p.plan_event=lambda *a,**k:None;p.transition=lambda *a:None
  p.safety_state=lambda *a:None
  def pump(*a):
   clock.value+=.05
   if len(calls)>=2:raise StopFixture
  p.pump=pump
  result=N(status='SUCCESS',path=((0.,0.),(0.,1.)),map_revision='a',cost_m=1.,
    minimum_clearance_m=2.,expanded=0,elapsed_s=0.,reason='fixture')
  def follow(*args,**kwargs):
   return N(status='TRACKING',path_index=1,velocity_xy=(0.,.005),yaw_rad=math.pi/2)
  with tempfile.TemporaryDirectory() as temporary:
   p.args=N(output=Path(temporary)/'flight')
   with patch.object(m.time,'monotonic',side_effect=lambda:clock.value),patch.object(m,'plan',return_value=result),patch.object(m,'follow_path',side_effect=follow),patch.object(m,'assess',return_value=N(action='GO',reason='HEALTHY',speed_limit_m_s=.3)):
    try:p.navigate_goal(0,{'goal_id':'north-map','timeout_s':5.},(0.,1.),math.pi/2,-1.2)
    except StopFixture:pass
    else:raise AssertionError('fixture expected one control tick')
  assert len(calls)==2 and calls[0][8:10]==(0.,0.),calls
  a=calls[-1]
  # With map rotated90deg from odom, map-north is odom-east, hence NED-east.
  assert abs(a[8])<1e-12 and abs(a[9]-.005/math.cos(pitch))<1e-12,a
  assert abs(a[14]-math.pi/2)<1e-12,a
  assert a[7]==-1.2 and a[10]==0.,a
  print(json.dumps({'pass':True,'velocity_ned':[a[8],a[9]]}))
 elif case=='persistent-control-time':
  # The same pilot object crosses a goal boundary; command timestamps survive it.
  with patch.object(m.time,'monotonic',return_value=100.):
   p.send_velocity((0.,0.),0.,-1.2,s)
   assert p.control_dt(s) is None
  assert p.control_wall==100. and p.control_sim==10.
  with patch.object(m.time,'monotonic',return_value=100.05):
   assert p.control_dt(s) is None # Advancing wall time cannot invent a sim tick.
   assert abs(p.control_dt(dict(s,clock_sim_s=10.04))-.04)<1e-10
  with patch.object(m.time,'monotonic',return_value=100.04):
   assert abs(p.control_dt(dict(s,clock_sim_s=10.06))-.04)<1e-10
  print(json.dumps({'pass':True}))
 elif case=='bad-control-time':
  p.control_wall=100.;p.control_sim=10.
  for wall,clock in [(99.99,10.),(100.21,10.),(100.05,9.99),(100.05,10.21),(100.05,math.nan)]:
   with patch.object(m.time,'monotonic',return_value=wall):
    try:p.control_dt(dict(s,clock_sim_s=clock))
    except RuntimeError:pass
    else:raise AssertionError(('bad control clock accepted',wall,clock))
  print(json.dumps({'pass':True}))
 elif case=='command-generation-vs-source-stamps':
  s['odom_stamp_sim_s']=9.9
  with patch.object(m.time,'monotonic',return_value=100.):p.send_velocity((0.,0.),0.,-1.2,s)
  assert records[-1]['source_sim_s']==9.9 and records[-1]['clock_sim_s']==10.
  assert p.control_sim==10.
  print(json.dumps({'pass':True}))
 elif case=='hold-clears-arrival':

  clock=N(value=100.)
  class Grid:
   revision='a'
   def segment_clear(self,*a):return True
   def segment_clearance(self,*a):return 2.
   def clearance(self,*a):return 2.
  p.max_extent=8.;p.planning_radius=.46;p.fault_recorded=False
  s['odom_velocity']=[0.,0.,0.];p.previous_yaw=math.pi/2
  def observation(*a):
   s['wall_monotonic_s']=clock.value;s['clock_sim_s']=10.+clock.value-100.
   s['odom_stamp_sim_s']=s['clock_sim_s']
   return s
  def pump(*a):clock.value+=.05
  p.observation=observation;p.pump=pump;p.current_grid=lambda *a:Grid()
  p.plan_event=lambda *a,**k:None;p.transition=lambda *a:None;p.safety_state=lambda *a:None
  decisions=N(count=0)
  def decision(*a):
   decisions.count+=1
   return N(action='GO' if decisions.count<=2 else 'HOLD',reason='fixture',speed_limit_m_s=.3)
  result=N(status='SUCCESS',path=((0.,0.),),map_revision='a')
  statuses=[];original_follow=m.follow_path
  def follow(*a,**k):
   result=original_follow(*a,**k);statuses.append(result.status);return result
  with tempfile.TemporaryDirectory() as temporary:
   p.args=N(output=Path(temporary)/'flight')
   with patch.object(m.time,'monotonic',side_effect=lambda:clock.value),patch.object(m,'plan',return_value=result),patch.object(m,'assess',side_effect=decision),patch.object(m,'follow_path',side_effect=follow):
    try:p.navigate_goal(0,{'goal_id':'hold-after-arrival','timeout_s':2.},(0.,0.),0.,-1.2)
    except RuntimeError as e:assert 'goal timeout' in str(e),str(e)
    else:raise AssertionError('unhealthy HOLD reused an old settled timer')
  assert 'ARRIVED' in statuses,statuses
  assert not any(r.get('event')=='NAV_GOAL_REACHED' for r in records)
  print(json.dumps({'pass':True}))
 elif case in ('zero-failure-land','log-failure-land'):

  landed=[]
  with tempfile.TemporaryDirectory() as temporary:
   root=Path(temporary);(root/'runtime').mkdir();launch=root/'runtime/launch.json';launch.write_text('{}')
   class FixturePilot:
    cleaning=False;arm_requested=True
    log=N(close=lambda:None);conn=N(close=lambda:None);executor=CompleteExecutor()
    def __init__(self,args):pass
    def run(self):raise RuntimeError('fixture source failure')
    def record(self,**r):
     if case=='log-failure-land':raise OSError('fixture full disk')
     records.append(r)
    def emergency_zero(self,*a):raise OSError('fixture zero send failure')
    def land(self):landed.append(True);return True
   args=['fixture','--launch',str(launch),'--output',str(root/'flight'),
      '--mapping-health',str(root/'health.json'),'--sensor-health',str(root/'sensors.json'),
      '--observations',str(root/'observations'),'--goals',str(root/'goals.json'),'--execute-sitl-navigation']
   with patch.object(m,'NavigationPilot',FixturePilot),patch.object(m.signal,'signal'),patch.object(sys,'argv',args):
    code=m.main()
   assert code==2 and landed==[True],(code,landed)
   if case!='log-failure-land':assert records[-1]['landing_disarm_verified'] is True
  print(json.dumps({'pass':True}))
 else:raise AssertionError('unknown fixture')
'''


@unittest.skipUnless(PYTHON.is_file(),'private MAVLink interpreter absent')
class AdapterFixtures(unittest.TestCase):
    def check_case(self,case):
        result=subprocess.run([str(PYTHON),'-c',FIXTURE,case],cwd=ROOT,capture_output=True,text=True,timeout=10)
        self.assertEqual(result.returncode,0,result.stdout+'\n'+result.stderr)
        self.assertTrue(json.loads(result.stdout.splitlines()[-1])['pass'])

    def test_mask_and_enu_ned_velocity(self):self.check_case('mask')
    def test_actual_velocity_scan_gate_during_turn(self):self.check_case('actual-scan')
    def test_route_scan_uses_native_bool_for_numpy_direction(self):self.check_case('blocked-route-scan')
    def test_uncompensated_lidar_offset_rejected(self):self.check_case('offset-scan')
    def test_mavlink_source_times_are_not_replaced_with_receive_time(self):self.check_case('source-times')
    def test_map_rotation_to_continuous_odom_velocity(self):self.check_case('map-odom-rotation')
    def test_tilted_map_preserves_fixed_odom_altitude(self):self.check_case('tilted-map-odom-rotation')
    def test_slow_hover_and_stalled_or_reversed_clocks(self):self.check_case('slow-hover')
    def test_stopping_route_and_clock_order(self):self.check_case('stop-plan')
    def test_lost_supervisor_aborts_but_allows_landing(self):self.check_case('lost-supervisor')
    def test_map_slot_during_publication_and_tampering(self):self.check_case('slot')
    def test_bounded_telemetry_drain(self):self.check_case('queued-flow')
    def test_camera_duplicate_reversal_and_staleness(self):self.check_case('camera-stamps')
    def test_land_attempt_survives_emergency_zero_failure(self):self.check_case('zero-failure-land')
    def test_land_attempt_survives_all_log_failures(self):self.check_case('log-failure-land')
    def test_excessive_tilt_inhibits_horizontal_scan_navigation(self):self.check_case('tilt-scan')
    def test_unhealthy_hold_does_not_reuse_arrival_timer(self):self.check_case('hold-clears-arrival')
    def test_persistent_command_timing_across_goal_boundaries(self):self.check_case('persistent-control-time')
    def test_bad_and_stalled_control_clocks_fail_closed(self):self.check_case('bad-control-time')
    def test_generation_clock_is_distinct_from_odometry_source_stamp(self):self.check_case('command-generation-vs-source-stamps')


if __name__=='__main__':unittest.main()
