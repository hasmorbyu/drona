"""Synthetic evaluator fixtures only; no flight or navigation implementation."""
import copy
import hashlib
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np

from phase3_metrics import (DEFAULTS, command_metrics, evaluate, fault_metrics,
                            goal_metrics, landing_evidence, map_revision,
                            obstruction_metrics, path_clearance, plan_metrics, segment_box_clearance)
from phase3_inject_obstacle import SDF, inject, validate_launch
from navigation.grid import Grid


def snapshot():
    data = {'frame_id': 'map', 'stamp_ns': 1000000000, 'width': 50, 'height': 50,
            'resolution': .1, 'origin': {'position': [0, 0, 0], 'quaternion_xyzw': [0, 0, 0, 1]},
            'data': [0]*2500, 'source': 'SYNTHETIC UNIT FIXTURE'}
    data['revision'] = map_revision(data)
    return data


def command(t, vx=.1, vy=0, **extra):
    return {'event': 'NAV_COMMAND', 'source_sim_s': t, 'clock_sim_s': t, 'wall_monotonic_s': 100+t,
            'velocity_odom_enu_mps': [vx, vy], 'velocity_ned_mps': [vy, vx],
            'yaw_ned_rad': 0., 'map_revision': snapshot()['revision'],
            'ages': {name+'_'+clock: .01 for name in ('odom', 'map', 'scan', 'tf', 'health') for clock in ('sim', 'wall')},
            'safety_action': 'MOVE', 'safety_reason': 'SYNTHETIC', **extra}


def fixture(root):
    """Complete synthetic artifact set for failure-injection of the checker."""
    run, evaluator = root/'run', root/'evaluator'
    for path in [run/'runtime/resources/drona_quad', run/'mapping-observation', run/'flight',
                 run/'localization', run/'navigation/maps', evaluator]:path.mkdir(parents=True)
    model = run/'runtime/resources/drona_quad/model.sdf'
    model.write_text('<sdf version="1.9"><model name="fixture"><link name="base_link"><collision name="guard"><geometry><box><size>.2 .2 .1</size></box></geometry></collision></link></model></sdf>')
    world = run/'runtime/fixture.sdf'
    world.write_text('<sdf version="1.9"><world name="fixture"><model name="wall_left"><pose>-.1 2.5 1 0 0 0</pose><link name="wall"><collision name="solid"><geometry><box><size>.1 5 2</size></box></geometry></collision></link></model></world></sdf>')
    launch = {'profile': 'gps_denied', 'partition': 'synthetic_fixture', 'world': 'fixture',
              'world_file': str(world), 'world_sha256': hashlib.sha256(world.read_bytes()).hexdigest(),
              'model_sha256': hashlib.sha256(model.read_bytes()).hexdigest()}
    (run/'runtime/launch.json').write_text(json.dumps(launch))
    grid = snapshot();revision = grid['revision'];map_path = run/'navigation/maps'/(revision+'.json')
    map_path.write_text(json.dumps(grid))
    plan = {'event': 'NAV_PLAN', 'status': 'SUCCESS', 'path': [[1., 1.], [1.2, 1.]],
            'map_revision': revision, 'map_snapshot': 'navigation/maps/'+revision+'.json',
            'map_snapshot_sha256': hashlib.sha256(map_path.read_bytes()).hexdigest(),
            'radius_m': .35, 'elapsed_s': .01, 'minimum_clearance_m': 1.,
            'start_map_xy_m': [1., 1.], 'goal_map_xy_m': [1.2, 1.],
            'source_sim_s': 1.4, 'wall_monotonic_s': 101.4}
    records = [{'event': 'NAV_FRAME_CALIBRATION', 'source_sim_s': .9, 'wall_monotonic_s': 100.9,
                'map_from_odom': {'translation': [0, 0, 0], 'yaw': 0},
                'initial_map_pose': [1, 1, 0], 'initial_odom_pose': [1, 1, 0]},
               {'event': 'NAV_GOAL_TARGET', 'goal_id': 'one', 'index': 0,
                'target_map_xy_m': [1.2, 1.], 'source_sim_s': 1.4, 'wall_monotonic_s': 101.4}, plan]
    records.extend(command(round(1.5+i*.05, 8)) for i in range(11))
    records.append({'event': 'NAV_GOAL_REACHED', 'goal_id': 'one', 'index': 0,
                    'target_map_xy_m': [1.2, 1.], 'source_sim_s': 2., 'wall_monotonic_s': 102.})
    for phase, times in [('takeoff', [1., 1.1, 1.2]), ('land', [2.6, 2.8, 3.])]:
        records.extend({'phase': phase, 'wall_monotonic_s': 100+t,
                        'message': {'mavpackettype': 'LOCAL_POSITION_NED', 'time_boot_ms': int(t*1000)}} for t in times)
    records += [{'phase': 'land', 'wall_monotonic_s': 103., 'message': {'mavpackettype': 'HEARTBEAT', 'base_mode': 0}},
                {'phase': 'land', 'wall_monotonic_s': 103.05, 'message': {'mavpackettype': 'EXTENDED_SYS_STATE', 'landed_state': 1}},
                {'phase': 'land', 'wall_monotonic_s': 103.1, 'result': 'PASS_PHASE3_NAVIGATION'}]
    records.sort(key=lambda r:r['wall_monotonic_s'])
    truth, observations = [], []
    for i in range(23):
        t = round(1+i*.1, 8);x = 1+.2*min(t-1, 1)
        z = .32+2.4*min(max(t-1, 0), .5) if t < 2.5 else .32+2.4*max(3-t, 0)
        xyz = [x, 1., z]
        truth.append({'sim_s': t, 'xyz_m': xyz, 'yaw_rad': 0.})
        covariance = np.eye(6)*.04
        observations.append({'kind': 'odom', 'stamp_ns': int(round(t*1e9)), 'position': xyz,
                             'quaternion_xyzw': [0,0,0,1], 'pose_covariance': covariance.ravel().tolist()})
    summary = {'role': 'EVALUATOR_ONLY synthetic fixture', 'status': 'OBSERVED', 'errors': [],
               'samples': len(truth), 'partition': launch['partition'], 'world': 'fixture', 'model': 'drona_quad_0'}
    goals = {'purpose': 'development_navigation_test', 'frame': 'initial_map',
             'goals': [{'goal_id': 'one', 'xy_m': [.2, 0], 'timeout_s': 60}]}
    write_jsonl(run/'flight/mavlink.jsonl', records)
    write_jsonl(run/'mapping-observation/observations.jsonl', observations)
    write_jsonl(evaluator/'trajectory.jsonl', truth)
    write_jsonl(run/'localization/observations.jsonl', [{'event':'estimator_sources','flags': {'cs_opt_flow': True}}])
    for path, value in [(run/'navigation-goals.json', goals), (run/'result.json', {'pass': True}), (evaluator/'summary.json', summary)]:path.write_text(json.dumps(value))
    return run, evaluator, records, plan


def write_jsonl(path, rows):path.write_text(''.join(json.dumps(row)+'\n' for row in rows))


class IndependentGeometry(unittest.TestCase):
    def test_revision_agrees_with_production_contract(self):
        grid = snapshot()
        grid['origin'] = {'position': [-.4, 1.5, 0.],
                          'quaternion_xyzw': [0., 0., math.sin(.3), math.cos(.3)]}
        self.assertEqual(map_revision(grid), Grid.from_snapshot(grid).revision)

    def test_face_intersection_and_corner_distances(self):
        low, high = np.array([[1.,1.]]), np.array([[2.,2.]])
        self.assertAlmostEqual(segment_box_clearance(np.array([0., 0.]), np.array([3., 3.]), low, high), 0.)
        self.assertAlmostEqual(segment_box_clearance(np.array([0., 3.]), np.array([3., 3.]), low, high), 1.)
        self.assertAlmostEqual(segment_box_clearance(np.array([0., 0.]), np.array([0., 0.]), low, high), math.sqrt(2))

    def test_unknown_and_occupied_squares_not_centres(self):
        grid = snapshot();grid['data'][10*50+10] = -1
        self.assertAlmostEqual(path_clearance(grid, [[.5,.95],[1.5,.95]]), .05)
        grid['data'][10*50+10] = 50
        self.assertAlmostEqual(path_clearance(grid, [[.5,.95],[1.5,.95]]), .05)

    def test_rotated_origin_and_boundary(self):
        grid = snapshot();grid['origin'] = {'position':[10,20,0], 'quaternion_xyzw':[0,0,math.sqrt(.5),math.sqrt(.5)]}
        self.assertAlmostEqual(path_clearance(grid, [[9,21],[8,21]]), 1.)
        self.assertLess(path_clearance(grid, [[10.1,21]]), 0)

    def test_malformed_origin_and_data(self):
        for mutate in [lambda g:g.update(width=-50), lambda g:g['data'].__setitem__(0, float('nan')),
                       lambda g:g['origin'].update(quaternion_xyzw=[1,0,0,0])]:
            grid = snapshot();mutate(grid)
            with self.assertRaises(ValueError):path_clearance(grid, [[1,1]])


class CommandChecking(unittest.TestCase):
    def rows(self):
        revision = snapshot()['revision']
        return [{'event':'NAV_PLAN','status':'SUCCESS','map_revision':revision,'source_sim_s':1.,'wall_monotonic_s':101.}]+[command(1.1),command(1.15),command(1.2)]

    def assess(self, rows):return command_metrics(rows, {snapshot()['revision']}, DEFAULTS)

    def test_valid_and_ned_conversion(self):
        self.assertTrue(self.assess(self.rows())['pass'])
        rows=self.rows();rows[-1]['velocity_ned_mps']=[.1,0]
        self.assertFalse(self.assess(rows)['checks']['ned_enu_conversion'])

    def test_stale_source_no_future_plan_and_clock_reset(self):
        rows=self.rows();rows[-1]['ages']['tf_sim']=-.2
        self.assertTrue(self.assess(rows)['checks']['source_freshness'])
        rows[-1]['ages']['tf_sim']=-.251
        self.assertFalse(self.assess(rows)['checks']['source_freshness'])
        rows=self.rows();rows[-1]['ages']['scan_sim']=.201
        self.assertFalse(self.assess(rows)['checks']['source_freshness'])
        rows=self.rows();rows[0]['wall_monotonic_s']=200
        self.assertFalse(self.assess(rows)['checks']['commands_have_valid_plan'])
        rows=self.rows();rows[-1]['clock_sim_s']=.9
        self.assertFalse(self.assess(rows)['checks']['command_clock_ordered'])

    def test_speed_acceleration_yaw_and_timing(self):
        rows=self.rows();rows[-1]['velocity_odom_enu_mps']=[.31,0];rows[-1]['velocity_ned_mps']=[0,.31]
        d=self.assess(rows);self.assertFalse(d['checks']['command_speed_bounded']);self.assertFalse(d['checks']['command_acceleration_bounded'])
        rows=self.rows();rows[-1]['yaw_ned_rad']=.2
        self.assertFalse(self.assess(rows)['checks']['yaw_rate_bounded'])
        rows=self.rows();rows[-1]['wall_monotonic_s']+=1
        self.assertFalse(self.assess(rows)['checks']['command_gap_bounded'])


class ArtifactChecking(unittest.TestCase):
    def test_tilted_initial_transform_projects_goal_at_flight_altitude(self):
        pitch = .15
        c, s = math.cos(pitch), math.sin(pitch)
        ground_z, flight_z = .2, 1.4
        initial_map_x = c+s*ground_z
        target_map = [c*1.2+s*flight_z, 1.]
        calibration = {
            'event': 'NAV_FRAME_CALIBRATION', 'source_sim_s': .9,
            'initial_map_pose': [initial_map_x, 1., 0.],
            'initial_odom_pose': [1., 1., 0.], 'initial_odom_z_m': ground_z,
            'initial_odom_forward': [1., 0., 0.], 'target_odom_z_m': flight_z,
            'map_from_odom': {'translation': [0., 0., 0.], 'yaw': 0.,
                              'quaternion_wxyz': [math.cos(pitch/2), 0., math.sin(pitch/2), 0.]},
        }
        goal = {'goal_id': 'one', 'xy_m': target_map, 'timeout_s': 60.}
        goals = {'frame': 'map', 'purpose': 'development_navigation_test', 'goals': [goal]}
        common = {'goal_id': 'one', 'index': 0, 'target_map_xy_m': target_map, 'source_sim_s': 2.}
        records = [calibration, dict(common, event='NAV_GOAL_TARGET', wall_monotonic_s=100.),
                   dict(common, event='NAV_GOAL_REACHED', wall_monotonic_s=102.)]
        truth = [{'sim_s': 2., 'xyz_m': [1.2, 1., 1.72]}]
        metrics = goal_metrics(goals, records, truth, np.eye(2), np.zeros(2), DEFAULTS)
        self.assertTrue(metrics['all_goals_physically_reached'])
        self.assertAlmostEqual(metrics['maximum_endpoint_error_m'], 0.)

    def test_complete_fixture_and_proposed_not_accepted(self):
        with tempfile.TemporaryDirectory() as temporary:
            run,evaluator,_,_=fixture(Path(temporary))
            report=evaluate(run,evaluator,thresholds={'status':'frozen','limits':DEFAULTS})
            self.assertTrue(report['pass'], report['failed_checks'])
            report=evaluate(run,evaluator,thresholds={'status':'proposed','limits':DEFAULTS})
            self.assertIsNone(report['pass'])

    def test_short_truth_forged_identity_and_missing_goal_fail(self):
        with tempfile.TemporaryDirectory() as temporary:
            run,evaluator,rows,_=fixture(Path(temporary))
            truth=[json.loads(l) for l in (evaluator/'trajectory.jsonl').read_text().splitlines()]
            write_jsonl(evaluator/'trajectory.jsonl',truth[:15])
            report=evaluate(run,evaluator,thresholds={'status':'frozen','limits':DEFAULTS})
            self.assertFalse(report['pass']);self.assertFalse(report['coverage']['checks']['full_flight_truth'])
        with tempfile.TemporaryDirectory() as temporary:
            run,evaluator,rows,_=fixture(Path(temporary));rows=[r for r in rows if r.get('event')!='NAV_GOAL_REACHED'];write_jsonl(run/'flight/mavlink.jsonl',rows)
            report=evaluate(run,evaluator,thresholds={'status':'frozen','limits':DEFAULTS})
            self.assertFalse(report['goals']['all_goals_physically_reached'])

    def test_map_hash_path_unknown_and_protected_margin(self):
        with tempfile.TemporaryDirectory() as temporary:
            run,_,rows,plan=fixture(Path(temporary));guard=math.sqrt(.02)
            report,_=plan_metrics(rows,run,guard,DEFAULTS);self.assertTrue(report['all_plans_valid'])
            plan['radius_m']=.2
            report,_=plan_metrics(rows,run,guard,DEFAULTS);self.assertFalse(report['all_plans_valid'])
            plan['radius_m']=.35;plan['map_snapshot_sha256']='0'*64
            report,_=plan_metrics(rows,run,guard,DEFAULTS);self.assertFalse(report['all_plans_valid'])
            plan['map_snapshot']='../outside.json'
            report,_=plan_metrics(rows,run,guard,DEFAULTS);self.assertFalse(report['all_plans_valid'])

    def test_goals_cannot_be_refitted_or_deadline_ignored(self):
        with tempfile.TemporaryDirectory() as temporary:
            run,evaluator,rows,_=fixture(Path(temporary))
            for r in rows:
                if r.get('event')=='NAV_GOAL_REACHED':r['target_map_xy_m']=[1.25,1]
            write_jsonl(run/'flight/mavlink.jsonl',rows)
            report=evaluate(run,evaluator,thresholds={'status':'frozen','limits':DEFAULTS})
            self.assertFalse(report['goals']['all_goals_physically_reached'])
            goals=json.loads((run/'navigation-goals.json').read_text());goals['goals'][0]['timeout_s']=1
            reached=next(r for r in rows if r.get('event')=='NAV_GOAL_REACHED');reached['target_map_xy_m']=[1.2,1];reached['wall_monotonic_s']=104
            write_jsonl(run/'flight/mavlink.jsonl',rows);(run/'navigation-goals.json').write_text(json.dumps(goals))
            report=evaluate(run,evaluator,thresholds={'status':'frozen','limits':DEFAULTS})
            self.assertFalse(report['goals']['all_goals_physically_reached'])

    def test_stale_disarm_and_relaxed_threshold_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            run,evaluator,rows,_=fixture(Path(temporary))
            final=next(r for r in rows if 'result' in r);final['wall_monotonic_s']=110
            self.assertFalse(landing_evidence(rows,'normal')['pass'])
            thresholds={'status':'frozen','limits':dict(DEFAULTS,min_guard_clearance_m=.149)}
            with self.assertRaises(ValueError):evaluate(run,evaluator,thresholds=thresholds)


class ExpectedFaultChecking(unittest.TestCase):
    def test_bounded_stop_landing_and_no_continuation(self):
        rows=[command(1.),{'message':{'mavpackettype':'EXTENDED_SYS_STATE','landed_state':2},'wall_monotonic_s':100.9},
              {'event':'FAULT_INJECTED','kind':'odom-loss','source_sim_s':1.1,'wall_monotonic_s':101.1},
              {'event':'SAFETY_TRANSITION','action':'LAND','reason':'stale odom','wall_monotonic_s':101.3},
              command(1.7,0),
              {'phase':'land','wall_monotonic_s':103.,'message':{'mavpackettype':'HEARTBEAT','base_mode':0}},
              {'phase':'land','wall_monotonic_s':103.05,'message':{'mavpackettype':'EXTENDED_SYS_STATE','landed_state':1}},
              {'phase':'land','wall_monotonic_s':103.1,'result':'FAIL','landing_disarm_verified':True}]
        report=fault_metrics({'pass':False},rows,'odom-loss',DEFAULTS);self.assertTrue(report['pass'],report)
        rows[2]['kind']='odom-stop'
        self.assertTrue(fault_metrics({'pass':False},rows,'odom-loss',DEFAULTS)['pass'])
        rows[2]['kind']='tf-stop'
        self.assertTrue(fault_metrics({'pass':False},rows,'tf-loss',DEFAULTS)['pass'])
        self.assertFalse(fault_metrics({'pass':False},rows,'odom-loss',DEFAULTS)['pass'])
        rows[2]['kind']='odom-stop'
        self.assertFalse(fault_metrics({'pass':True},rows,'odom-loss',DEFAULTS)['pass'])
        rows[4]['velocity_odom_enu_mps']=[.01,0]
        self.assertFalse(fault_metrics({'pass':False},rows,'odom-loss',DEFAULTS)['checks']['bounded_stop_response'])

    def test_blocked_requires_typed_planner_failure(self):
        rows=[command(1.),{'message':{'mavpackettype':'EXTENDED_SYS_STATE','landed_state':2},'wall_monotonic_s':100.9},
              {'event':'FAULT_INJECTED','kind':'blocked-route','source_sim_s':1.1,'wall_monotonic_s':101.1},
              {'event':'SAFETY_TRANSITION','action':'HOLD','reason':'blocked','wall_monotonic_s':101.3},
              {'wall_monotonic_s':103.,'message':{'mavpackettype':'HEARTBEAT','base_mode':0}},
              {'wall_monotonic_s':103.05,'message':{'mavpackettype':'EXTENDED_SYS_STATE','landed_state':1}},
              {'wall_monotonic_s':103.1,'result':'FAIL','landing_disarm_verified':True}]
        self.assertFalse(fault_metrics({'pass':False},rows,'blocked-route',DEFAULTS)['checks']['typed_blocked_plan'])
        rows.append({'event':'NAV_PLAN','status':'NO_PATH','wall_monotonic_s':101.2})
        self.assertTrue(fault_metrics({'pass':False},rows,'blocked-route',DEFAULTS)['pass'])

    def test_emergency_zero_may_honestly_have_no_source_clock(self):
        rows=CommandChecking().rows()
        rows.append(command(1.25,0,source_sim_s=None,clock_sim_s=None,ages={},safety_action='LAND',emergency_command=True))
        self.assertTrue(command_metrics(rows,{snapshot()['revision']},DEFAULTS,allow_emergency=True)['checks']['finite_commands'])
        self.assertFalse(command_metrics(rows,{snapshot()['revision']},DEFAULTS)['pass'])
        rows[-1]['velocity_odom_enu_mps']=[.01,0]
        self.assertFalse(command_metrics(rows,{snapshot()['revision']},DEFAULTS,allow_emergency=True)['checks']['finite_commands'])

    def test_blocked_route_accounts_for_collider_appearance_and_braking(self):
        rows = [command(1.),
                {'message':{'mavpackettype':'EXTENDED_SYS_STATE','landed_state':2},'wall_monotonic_s':100.9},
                {'event':'FAULT_INJECTED','kind':'blocked-route','wall_monotonic_s':101.1},
                {'event':'SAFETY_TRANSITION','action':'HOLD','wall_monotonic_s':101.7},
                {'event':'NAV_PLAN','status':'NO_PATH','wall_monotonic_s':101.8},
                command(2.05,0),
                {'phase':'land','wall_monotonic_s':103.,'message':{'mavpackettype':'HEARTBEAT','base_mode':0}},
                {'phase':'land','wall_monotonic_s':103.05,'message':{'mavpackettype':'EXTENDED_SYS_STATE','landed_state':1}},
                {'phase':'land','wall_monotonic_s':103.1,'result':'FAIL','landing_disarm_verified':True}]
        appearance = {'entity':'phase3_test_blocking_wall',
                      'last_absent':{'receipt_wall_s':101.5,'sim_s':1.5},
                      'first_present':{'receipt_wall_s':101.54,'sim_s':1.501}}
        self.assertFalse(fault_metrics({'pass':False},rows,'blocked-route',DEFAULTS)['pass'])
        result = fault_metrics({'pass':False},rows,'blocked-route',DEFAULTS,appearance)
        self.assertTrue(result['pass'],result)
        rows[5] = command(2.05,.01)
        result = fault_metrics({'pass':False},rows,'blocked-route',DEFAULTS,appearance)
        self.assertFalse(result['checks']['bounded_source_stop'])
        self.assertFalse(result['checks']['bounded_stop_response'])

    def test_unreachable_goal_is_not_a_fake_dynamic_injection(self):
        rows=[command(1.), {'message':{'mavpackettype':'EXTENDED_SYS_STATE','landed_state':2},'wall_monotonic_s':100.9},
              {'event':'NAV_GOAL_REACHED','index':0,'wall_monotonic_s':101.},
              {'event':'NAV_GOAL_TARGET','index':1,'wall_monotonic_s':101.05},
              {'event':'SAFETY_TRANSITION','action':'HOLD','reason':'NO_SAFE_PATH','wall_monotonic_s':101.1},
              {'event':'NAV_PLAN','status':'INVALID_GOAL','wall_monotonic_s':101.2},
              command(1.7,0),
              {'wall_monotonic_s':103.,'message':{'mavpackettype':'HEARTBEAT','base_mode':0}},
              {'wall_monotonic_s':103.05,'message':{'mavpackettype':'EXTENDED_SYS_STATE','landed_state':1}},
              {'wall_monotonic_s':103.1,'result':'FAIL','landing_disarm_verified':True}]
        self.assertTrue(fault_metrics({'pass':False},rows,'unreachable-goal',DEFAULTS)['pass'])
        self.assertFalse(fault_metrics({'pass':False},rows,'blocked-route',DEFAULTS)['pass'])
        self.assertFalse(fault_metrics({'pass':False},rows[:5]+rows[6:],'unreachable-goal',DEFAULTS)['pass'])


class PhysicalObstacleEvidence(unittest.TestCase):
    def test_wrong_profile_and_world_refused_before_any_service(self):
        for launch in ({}, {'profile':'gps_denied','ros_domain':72,'world':'m02_l_bend'}):
            with self.assertRaises(ValueError):validate_launch(launch)

    def test_success_false_response_and_reused_evidence(self):
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);launch=root/'launch.json';launch.write_text(json.dumps({'world':'m01_straight'}))
            with patch('phase3_inject_obstacle.validate_launch',return_value='drona_phase2_fixture'), patch('phase3_inject_obstacle.subprocess.run',return_value=SimpleNamespace(returncode=0,stdout='data: true\n\n',stderr='')) as run:
                report=inject(launch,root/'success.json');self.assertTrue(report['request_success']);self.assertEqual(run.call_args.kwargs['env']['GZ_PARTITION'],'drona_phase2_fixture')
                self.assertNotIn('shell',run.call_args.kwargs)
                with self.assertRaises(FileExistsError):inject(launch,root/'success.json')
                self.assertEqual(run.call_count,1)
            with patch('phase3_inject_obstacle.validate_launch',return_value='drona_phase2_fixture'), patch('phase3_inject_obstacle.subprocess.run',return_value=SimpleNamespace(returncode=0,stdout='data: false\n',stderr='')):
                report=inject(launch,root/'failed.json');self.assertFalse(report['request_success'])
                self.assertFalse(json.loads((root/'failed.json').read_text())['request_success'])

    def test_dynamic_collider_augments_geometry_and_requires_sensed_cells(self):
        with tempfile.TemporaryDirectory() as temporary:
            run,evaluator,records,plan=fixture(Path(temporary))
            launch=json.loads((run/'runtime/launch.json').read_text());evidence={'kind':'blocked-route','request_success':True,
              'world':launch['world'],'partition':launch['partition'], 'launch_sha256':hashlib.sha256((run/'runtime/launch.json').read_bytes()).hexdigest(),
              'sdf':SDF,'sdf_sha256':hashlib.sha256(SDF.encode()).hexdigest(),'wall_monotonic_s':101.6}
            (evaluator/'physical-obstruction.json').write_text(json.dumps(evidence))
            truth=[json.loads(l) for l in (evaluator/'trajectory.jsonl').read_text().splitlines()]
            alignment={'initial_world_from_map_yaw_rad':0.,'initial_world_from_map_translation_m':[0.,0.]}
            result=obstruction_metrics(evaluator,run,launch,records,truth,math.sqrt(.02),alignment)
            self.assertFalse(result['new_occupied_cells_observed'])
            grid=snapshot()
            for y in (1,2,3):
                for x in (6,7):grid['data'][y*50+x]=100
            grid['revision']=map_revision(grid);p=run/'navigation/maps'/(grid['revision']+'.json');p.write_text(json.dumps(grid))
            after=dict(plan,status='NO_PATH',path=[],map_revision=grid['revision'],map_snapshot='navigation/maps/'+p.name,
                       map_snapshot_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),wall_monotonic_s=102.)
            records.append(after)
            result=obstruction_metrics(evaluator,run,launch,records,truth,math.sqrt(.02),alignment)
            self.assertTrue(result['new_occupied_cells_observed']);self.assertEqual(result['maximum_occupied_cells_after'],6)
            evidence['sdf_sha256']='bad';(evaluator/'physical-obstruction.json').write_text(json.dumps(evidence))
            with self.assertRaises(ValueError):obstruction_metrics(evaluator,run,launch,records,truth,math.sqrt(.02),alignment)


if __name__=='__main__':unittest.main()
