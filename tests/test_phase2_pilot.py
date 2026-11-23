"""Non-controlling pilot/interlock fixtures; these do not prove flight safety.

Pilot checks run in the private MAVLink interpreter without constructing a
connection or calling Pilot.__init__. No simulator or physical vehicle is used.
"""
import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
PILOT_PYTHON = ROOT / '.cache/px4-venv/bin/python'
spec = importlib.util.spec_from_file_location(
    'phase2_development_interlock', ROOT / 'infra/development_interlock.py')
interlock = importlib.util.module_from_spec(spec)
spec.loader.exec_module(interlock)


PILOT_FIXTURE = r'''
import json
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, 'infra')
import flight_gps_denied as module

case = json.loads(sys.argv[1])
now = time.monotonic()
position = SimpleNamespace(x=0., y=0., z=-1.2, vx=0., vy=0., vz=0.)
messages = {
    'LOCAL_POSITION_NED': position,
    'ATTITUDE': SimpleNamespace(roll=0., pitch=0., yaw=0.,
                               rollspeed=0., pitchspeed=0., yawspeed=0.),
    'ESTIMATOR_STATUS': SimpleNamespace(flags=47 | 256),
    'OPTICAL_FLOW_RAD': SimpleNamespace(integrated_x=0., integrated_y=0.,
        integrated_xgyro=0., integrated_ygyro=0., integrated_zgyro=0.,
        integration_time_us=40000),
    'DISTANCE_SENSOR': SimpleNamespace(orientation=25, min_distance=2,
                                     current_distance=120, max_distance=600),
    'HEARTBEAT': SimpleNamespace(base_mode=128),
}
with patch.object(module.mavutil, 'mavlink_connection',
                  side_effect=AssertionError('fixture must never connect')):
    pilot = module.Pilot.__new__(module.Pilot)
    pilot.state = {name: (now, message) for name, message in messages.items()}
    pilot.quality = [255] * 20
    for name, changes in case.get('messages', {}).items():
        for field, value in changes.items():
            setattr(pilot.state[name][1], field,
                    float('nan') if value == 'NaN' else value)
    for name, age in case.get('ages', {}).items():
        pilot.state[name] = (now - age, pilot.state[name][1])
    for name in case.get('missing', []):
        del pilot.state[name]
    if 'qualities' in case:
        pilot.quality = case['qualities']
    try:
        result = pilot.valid()
    except RuntimeError as error:
        print(json.dumps({'accepted': False, 'reason': str(error)}))
    else:
        assert result is position
        print(json.dumps({'accepted': True}))
'''


@unittest.skipUnless(PILOT_PYTHON.is_file(), 'private pymavlink interpreter absent')
class PilotValidityFixtures(unittest.TestCase):
    def check_case(self, case, accepted=False, reason=None):
        result = subprocess.run(
            [str(PILOT_PYTHON), '-c', PILOT_FIXTURE, json.dumps(case)],
            cwd=ROOT, capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        outcome = json.loads(result.stdout)
        self.assertIs(outcome['accepted'], accepted, outcome)
        if reason:
            self.assertIn(reason, outcome.get('reason', ''))

    def test_fresh_sensor_estimate_is_accepted_without_a_connection(self):
        self.check_case({}, accepted=True)

    def test_each_consumed_attitude_component_must_be_finite(self):
        for field in ['roll', 'pitch', 'yaw', 'rollspeed', 'pitchspeed', 'yawspeed']:
            with self.subTest(field=field):
                self.check_case({'messages': {'ATTITUDE': {field: 'NaN'}}},
                                reason='nonfinite attitude')

    def test_each_consumed_flow_component_must_be_finite(self):
        for field in ['integrated_x', 'integrated_y', 'integrated_xgyro',
                      'integrated_ygyro', 'integrated_zgyro']:
            with self.subTest(field=field):
                self.check_case({'messages': {'OPTICAL_FLOW_RAD': {field: 'NaN'}}},
                                reason='nonfinite optical flow')

    def test_flow_integration_interval_must_be_bounded_and_positive(self):
        for interval in [0, -1, 200001]:
            with self.subTest(interval=interval):
                self.check_case({'messages': {'OPTICAL_FLOW_RAD': {
                    'integration_time_us': interval}}}, reason='integration interval')

    def test_range_outside_reported_physical_bounds_is_rejected(self):
        for changes in [{'current_distance': 0}, {'current_distance': 601},
                        {'min_distance': 0}, {'max_distance': 2}]:
            with self.subTest(changes=changes):
                self.check_case({'messages': {'DISTANCE_SENSOR': changes}},
                                reason='range outside physical sensor limits')

    def test_range_must_face_downward(self):
        self.check_case({'messages': {'DISTANCE_SENSOR': {'orientation': 0}}},
                        reason='not physically downward')

    def test_stale_or_missing_heartbeat_inhibits_progress(self):
        self.check_case({'ages': {'HEARTBEAT': 2}}, reason='heartbeat missing/stale')
        self.check_case({'missing': ['HEARTBEAT']}, reason='heartbeat missing/stale')

    def test_stale_sensor_state_inhibits_progress(self):
        self.check_case({'ages': {'LOCAL_POSITION_NED': 1}},
                        reason='LOCAL_POSITION_NED missing/stale')

    def test_low_quality_flow_inhibits_progress(self):
        self.check_case({'qualities': [99] * 20}, reason='usable optical flow')
        # Old good flow must not mask a current window with poor measurements.
        self.check_case({'qualities': [255] * 50 + [0] * 20},
                        reason='usable optical flow')


class DevelopmentProgressInterlockFixtures(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        self.mapping = self.directory / 'mapping.json'
        self.sensors = self.directory / 'sensors.json'
        self.now = 1_700_000_000.
        self.write_mapping({'ready': True})
        self.sensors.write_text(json.dumps({'pass': True}))

    def write_mapping(self, content, age=.25):
        self.mapping.write_text(json.dumps(content))
        timestamp = self.now - age
        os.utime(self.mapping, (timestamp, timestamp))

    def error(self):
        return interlock.progress_error(self.mapping, self.sensors, now=self.now)

    def test_fresh_ready_mapping_and_passed_sensors_allow_progress(self):
        self.assertIsNone(self.error())

    def test_missing_mapping_or_sensor_artifact_inhibits_progress(self):
        self.mapping.unlink()
        self.assertIn('unavailable', self.error())
        self.write_mapping({'ready': True})
        self.sensors.unlink()
        self.assertIn('unavailable', self.error())

    def test_stale_and_future_mapping_health_inhibit_progress(self):
        for age in [1.6, -.1]:
            with self.subTest(age=age):
                self.write_mapping({'ready': True}, age=age)
                self.assertIn('stale/future', self.error())

    def test_unready_mapping_cannot_authorize_xy(self):
        for content in [{'ready': False}, {}, {'ready': 'true'}]:
            with self.subTest(content=content):
                self.write_mapping(content)
                self.assertIn('not ready', self.error())

    def test_failed_or_missing_sensor_pass_cannot_authorize_xy(self):
        for content in [{'pass': False}, {}, {'pass': 'true'}]:
            with self.subTest(content=content):
                self.sensors.write_text(json.dumps(content))
                self.assertIn('has not passed', self.error())

    def test_malformed_health_artifacts_inhibit_progress(self):
        self.mapping.write_text('{incomplete')
        self.assertIn('unavailable', self.error())
        self.write_mapping({'ready': True})
        self.sensors.write_text('{incomplete')
        self.assertIn('unavailable', self.error())


class DevelopmentFrameFixtures(unittest.TestCase):
    def test_legacy_default_and_explicit_odom_enu_are_heading_independent(self):
        for yaw in [0,.73,math.pi/2,-math.pi]:
            with self.subTest(yaw=yaw):
                self.assertEqual(interlock.development_target_ned([2,-1],[10,20,-.1],yaw),
                                 (9,22,-.1))
                self.assertEqual(interlock.development_target_ned([2,-1],[10,20,-.1],yaw,'odom_enu'),
                                 (9,22,-.1))

    def test_launch_forward_and_left_signs_at_cardinal_headings(self):
        for yaw,expected in [(0,(12,17)),(math.pi/2,(13,22)),
                             (-math.pi/2,(7,18)),(math.pi,(8,23))]:
            with self.subTest(yaw=yaw):
                target=interlock.development_target_ned([2,3],[10,20,-.1],yaw,'launch_aligned_enu')
                self.assertAlmostEqual(target[0],expected[0])
                self.assertAlmostEqual(target[1],expected[1])
                self.assertEqual(target[2],-.1)

    def test_nonzero_heading_preserves_components_in_fixed_launch_basis(self):
        yaw=.73;origin=[.2,-.3,.1];offset=[2,-.5]
        target=interlock.development_target_ned(offset,origin,yaw,'launch_aligned_enu')
        dx,dy=target[0]-origin[0],target[1]-origin[1]
        # Inverse projection into the initial forward/left basis is the test
        # definition, independently of the implementation's target expression.
        self.assertAlmostEqual(dx*math.cos(yaw)+dy*math.sin(yaw),offset[0])
        self.assertAlmostEqual(dx*math.sin(yaw)-dy*math.cos(yaw),offset[1])
        self.assertAlmostEqual(math.hypot(dx,dy),math.hypot(*offset))

    def test_sensor_heading_offset_is_not_assumed_to_be_exact_east(self):
        yaw=math.pi/2+.0447
        aligned=interlock.development_target_ned([4.8,0],[0,0,0],yaw,'launch_aligned_enu')
        legacy=interlock.development_target_ned([4.8,0],[0,0,0],yaw)
        self.assertEqual(legacy,(0,4.8,0))
        self.assertLess(aligned[0],-.21)
        self.assertGreater(aligned[0],-.22)
        self.assertAlmostEqual(math.hypot(*aligned[:2]),4.8)

    def test_unknown_or_unspecified_explicit_frame_is_rejected(self):
        for frame in ['body','map','launch_enu','',None,False,[]]:
            with self.subTest(frame=frame), self.assertRaisesRegex(ValueError,'frame'):
                interlock.development_target_ned([0,0],[0,0,0],0,frame)

    def test_nonfinite_heading_and_origin_calibration_are_rejected(self):
        for value in [float('nan'),float('inf'),-float('inf'),True,'0']:
            with self.subTest(yaw=value), self.assertRaisesRegex(ValueError,'sensor yaw'):
                interlock.development_target_ned([0,0],[0,0,0],value,'launch_aligned_enu')
        for axis in range(3):
            origin=[0,0,0];origin[axis]=float('nan')
            with self.subTest(origin_axis=axis), self.assertRaisesRegex(ValueError,'launch origin'):
                interlock.development_target_ned([0,0],origin,0,'launch_aligned_enu')

    def test_nonfinite_or_malformed_offsets_origins_and_overflow_are_rejected(self):
        for offset in [[float('nan'),0],[0,float('inf')],[True,0],['1',0],[],[0,0,0],None]:
            with self.subTest(offset=offset), self.assertRaisesRegex(ValueError,'test offset'):
                interlock.development_target_ned(offset,[0,0,0],0,'launch_aligned_enu')
        for origin in [[],[0,0],[0,0,0,0],None]:
            with self.subTest(origin=origin), self.assertRaisesRegex(ValueError,'launch origin'):
                interlock.development_target_ned([0,0],origin,0,'launch_aligned_enu')
        with self.assertRaisesRegex(ValueError,'target must be finite'):
            interlock.development_target_ned([1e308,1e308],[1e308,1e308,0],math.pi/4,'launch_aligned_enu')


PREARM_FIXTURE=r'''
import json,sys,tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
sys.path.insert(0,'infra')
import flight_gps_denied as module
case=json.loads(sys.argv[1]);clock=[100.];records=[]
with tempfile.TemporaryDirectory() as temp, patch.object(module.mavutil,'mavlink_connection',side_effect=AssertionError('never connect')):
 root=Path(temp);mapping=root/'mapping.json';sensor=root/'sensor.json'
 sensor.write_text(json.dumps({'pass':case.get('sensors',True)}))
 mapping.write_text(json.dumps({'ready':False}))
 pilot=module.Pilot.__new__(module.Pilot)
 pilot.args=SimpleNamespace(mapping_health=mapping,sensor_health=sensor)
 pilot.record=lambda **row:records.append(row)
 def valid():
  if case.get('invalid_source'):raise RuntimeError('source invalid')
  return SimpleNamespace(x=0.,y=0.,z=0.)
 pilot.valid=valid
 def pump(seconds):
  clock[0]+=.1
  elapsed=clock[0]-100.
  ready=case.get('ready',False) or elapsed>=case.get('becomes_ready_at',999.)
  if case.get('brief_loss') and .29<elapsed<.41:ready=False
  mapping.write_text(json.dumps({'ready':ready}))
 pilot.pump=pump
 with patch.object(module.time,'monotonic',side_effect=lambda:clock[0]):
  try:
   pilot.wait_for_prearm_mapping(timeout=.8,stable_seconds=.25)
   result={'accepted':True,'elapsed':clock[0]-100.,'records':records}
  except RuntimeError as error:result={'accepted':False,'reason':str(error),'elapsed':clock[0]-100.}
 print(json.dumps(result))
'''


ARM_RACE_FIXTURE=r'''
import json,sys,tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock,patch
sys.path.insert(0,'infra')
import flight_gps_denied as module
case=json.loads(sys.argv[1]);records=[]
with tempfile.TemporaryDirectory() as temp:
 root=Path(temp);pilot=SimpleNamespace(cleaning=False,arm_requested=case.get('requested',False),
  state={'HEARTBEAT':(0,SimpleNamespace(base_mode=128 if case.get('heartbeat_armed') else 17))},
  record=lambda **row:records.append(row),land=Mock(return_value=True),
  log=SimpleNamespace(close=lambda:None),conn=SimpleNamespace(close=lambda:None),
  run=Mock(side_effect=RuntimeError('interrupted before next heartbeat')))
 if case.get('land_error'):pilot.land.side_effect=OSError('link unavailable')
 args=['probe','--launch',str(root/'runtime/launch.json'),'--output',str(root/'flight'),
  '--execute-sitl-flight','--mapping-health',str(root/'map/status.json'),'--sensor-health',str(root/'sensors.json')]
 with patch.object(sys,'argv',args),patch.object(module,'Pilot',return_value=pilot),patch.object(module.mavutil,'mavlink_connection',side_effect=AssertionError('never connect')):
  code=module.main()
 print(json.dumps({'exit_code':code,'land_calls':pilot.land.call_count,'records':records}))
'''


@unittest.skipUnless(PILOT_PYTHON.is_file(), 'private pymavlink interpreter absent')
class PrearmMappingFixtures(unittest.TestCase):
    def probe(self,code,case):
        result=subprocess.run([str(PILOT_PYTHON),'-c',code,json.dumps(case)],cwd=ROOT,
            capture_output=True,text=True,timeout=10)
        self.assertEqual(result.returncode,0,result.stderr)
        return json.loads(result.stdout.splitlines()[-1])

    def test_stable_ready_map_allows_prearm_gate(self):
        result=self.probe(PREARM_FIXTURE,{'ready':True})
        self.assertTrue(result['accepted']);self.assertGreaterEqual(result['elapsed'],.35)

    def test_never_ready_or_failed_sensors_cannot_finish_prearm_gate(self):
        for case in [{},{'ready':True,'sensors':False}]:
            with self.subTest(case=case):
                result=self.probe(PREARM_FIXTURE,case)
                self.assertFalse(result['accepted']);self.assertIn('prearm mapping gate',result['reason'])

    def test_readiness_loss_restarts_continuous_gate(self):
        result=self.probe(PREARM_FIXTURE,{'ready':True,'brief_loss':True})
        self.assertTrue(result['accepted']);self.assertGreaterEqual(result['elapsed'],.65)

    def test_source_invalid_prevents_ready_map_from_overriding_it(self):
        result=self.probe(PREARM_FIXTURE,{'ready':True,'invalid_source':True})
        self.assertFalse(result['accepted']);self.assertEqual(result['reason'],'source invalid')

    def test_arm_request_before_heartbeat_still_requires_landing(self):
        result=self.probe(ARM_RACE_FIXTURE,{'requested':True})
        self.assertEqual(result['land_calls'],1);self.assertTrue(result['records'][-1]['landing_disarm_verified'])

    def test_no_arm_request_and_unarmed_heartbeat_does_not_send_landing(self):
        result=self.probe(ARM_RACE_FIXTURE,{})
        self.assertEqual(result['land_calls'],0)

    def test_failed_landing_is_explicitly_unverified(self):
        result=self.probe(ARM_RACE_FIXTURE,{'requested':True,'land_error':True})
        self.assertEqual(result['land_calls'],1);self.assertFalse(result['records'][-1]['landing_disarm_verified'])
        self.assertEqual(result['records'][-2]['event'],'LANDING_VERIFICATION_FAILED')


if __name__ == '__main__':
    unittest.main()
