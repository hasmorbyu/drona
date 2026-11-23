"""Independent checks that accuracy metrics cannot hide drift with a final fit."""
import importlib.util
import math
from pathlib import Path
import tempfile
import unittest
import numpy as np
spec=importlib.util.spec_from_file_location('phase2_metrics',Path(__file__).with_name('phase2_metrics.py'))
metrics=importlib.util.module_from_spec(spec);spec.loader.exec_module(metrics)


class MetricChecks(unittest.TestCase):
    def test_known_initial_frame_alignment_and_real_drift(self):
        pairs=[]
        for index in range(11):
            t=index/10
            pairs.append(({'stamp_ns':int(t*1e9),'position':[t,0,1],'quaternion_xyzw':[0,0,0,1]},
                          {'sim_s':t,'xyz_m':[4+t,2+.2*t,1],'yaw_rad':0}))
        result,rotation,offset=metrics.trajectory_metrics(pairs)
        np.testing.assert_allclose(offset,[4,2])
        self.assertAlmostEqual(result['final_horizontal_error_m'],.2)
        self.assertGreater(result['horizontal_rmse_m'],.1)

    def test_pairing_rejects_unobserved_and_out_of_time_truth(self):
        obs=[{'stamp_ns':1_000_000_000},{'stamp_ns':2_000_000_000}]
        truth=[{'sim_s':1.02},{'sim_s':2.2}]
        result=metrics.paired(obs,truth)
        self.assertEqual(len(result),1)
        with self.assertRaises(ValueError):metrics.trajectory_metrics(result)


class EvidenceCoverageChecks(unittest.TestCase):
    def setUp(self):
        self.odom=[{'stamp_ns':index*100_000_000} for index in range(101)]
        self.truth=[{'sim_s':index/10,'xyz_m':[0,0,1],'yaw_rad':0} for index in range(102)]
        self.flight=[
            {'phase':'takeoff','message':{'mavpackettype':'LOCAL_POSITION_NED','time_boot_ms':2000}},
            {'phase':'land','message':{'mavpackettype':'LOCAL_POSITION_NED','time_boot_ms':9000}},
            {'phase':'land','wall_elapsed':10,'message':{'mavpackettype':'HEARTBEAT','base_mode':17}},
            {'phase':'land','wall_elapsed':10,'message':{'mavpackettype':'EXTENDED_SYS_STATE','landed_state':1}},
            {'phase':'land','wall_elapsed':10.1,'result':'PASS_GPS_DENIED_DEVELOPMENT_FLIGHT'}]
        self.launch={'partition':'test_phase2','world':'m01_straight'}

    def coverage(self,truth=None,odom=None,summary_override=None):
        truth=self.truth if truth is None else truth
        summary={'role':'EVALUATOR_ONLY','status':'INTERRUPTED','errors':[],
            'samples':len(truth),'partition':'test_phase2','world':'m01_straight','model':'drona_quad_0'}
        summary.update(summary_override or {})
        return metrics.evidence_coverage(self.odom if odom is None else odom,truth,self.flight,self.launch,summary)[0]

    def test_complete_flight_survives_orderly_evaluator_shutdown(self):
        report=self.coverage()
        self.assertTrue(report['pass'])
        self.assertEqual(report['odometry_pair_fraction'],1)
        self.assertTrue(report['landing_disarm_verified'])

    def test_stationary_truth_prefix_cannot_hide_missing_flight(self):
        report=self.coverage(truth=self.truth[:16])
        self.assertFalse(report['pass'])
        self.assertFalse(report['checks']['odometry_pair_coverage'])
        self.assertFalse(report['checks']['flight_takeoff_through_landing_covered'])
        self.assertEqual(report['unmatched_odometry_samples'],85)

    def test_late_truth_start_cannot_hide_takeoff(self):
        report=self.coverage(truth=self.truth[30:])
        self.assertFalse(report['pass'])
        self.assertFalse(report['checks']['flight_takeoff_through_landing_covered'])

    def test_complete_odom_overlap_still_requires_landing_truth(self):
        report=self.coverage(truth=self.truth[:81],odom=self.odom[:71])
        self.assertEqual(report['odometry_pair_fraction'],1)
        self.assertFalse(report['checks']['flight_takeoff_through_landing_covered'])

    def test_gap_and_collector_errors_are_not_silently_dropped(self):
        report=self.coverage(truth=[row for row in self.truth if not 4<=row['sim_s']<=5])
        self.assertFalse(report['checks']['truth_maximum_gap'])
        self.assertGreater(report['truth_maximum_gap_sim_s'],1)
        report=self.coverage(summary_override={'errors':['simulation timestamp reset']})
        self.assertFalse(report['checks']['evaluator_summary_valid'])

    def test_order_and_finite_physical_timestamps_are_required(self):
        with self.assertRaisesRegex(ValueError,'strictly increasing'):
            self.coverage(truth=[self.truth[0],self.truth[0],*self.truth[1:]])
        with self.assertRaisesRegex(ValueError,'nonfinite'):
            self.coverage(truth=[{**self.truth[0],'sim_s':float('nan')},*self.truth[1:]])

    def test_landing_claim_requires_fresh_ground_and_disarm(self):
        self.flight[2]['message']['base_mode']=145
        self.assertFalse(self.coverage()['landing_disarm_verified'])
        self.flight[2]['message']['base_mode']=17
        self.flight[3]['wall_elapsed']=1
        self.assertFalse(self.coverage()['landing_disarm_verified'])


class ManeuverExposureChecks(unittest.TestCase):
    def setUp(self):
        self.rotation=metrics.rotation(np.pi/2)
        self.truth=[{'sim_s':4.,'xyz_m':[4,3.2,1],'yaw_rad':0},
            {'sim_s':8.,'xyz_m':[4,2,1],'yaw_rad':0}]
        self.plan={'development_maneuvers':{'maneuvers':[{'enu_offset_m':[1.2,0]},{'enu_offset_m':[0,0]}]}}
        self.events=[{'event':'MANEUVER_COMPLETED','index':0,'source_sim_s':4.,'enu_offset_m':[1.2,0]},
            {'event':'MANEUVER_COMPLETED','index':1,'source_sim_s':8.,'enu_offset_m':[0,0]}]

    def exposure(self,events=None,truth=None):
        return metrics.maneuver_exposure(self.events if events is None else events,
            self.truth if truth is None else truth,self.plan,self.rotation,[4,2,0])

    def test_every_expected_endpoint_is_physically_observed_in_fixed_frame(self):
        result=self.exposure()
        self.assertTrue(result['all_actual_targets_observed'])
        self.assertAlmostEqual(result['maneuver_endpoint_max_error_m'],0)
        self.assertEqual(result['maneuver_records'],2)

    def test_old_or_truncated_flight_cannot_claim_maze_exposure(self):
        self.assertFalse(self.exposure(events=[])['all_actual_targets_observed'])
        self.assertFalse(self.exposure(events=self.events[:1])['all_actual_targets_observed'])
        result=self.exposure(truth=self.truth[:1])
        self.assertFalse(result['all_actual_targets_observed'])
        self.assertEqual(result['maneuver_records'],2)
        self.assertFalse(result['maneuver_endpoints'][1]['paired'])

    def test_wrong_route_or_endpoint_miss_is_not_fitted_away(self):
        self.events[1]['enu_offset_m']=[1,0]
        result=self.exposure()
        self.assertFalse(result['all_actual_targets_observed'])
        self.assertAlmostEqual(result['maneuver_endpoint_max_error_m'],1)

    def test_launch_aligned_frame_uses_initial_physical_yaw_without_compass_bias(self):
        self.plan['development_maneuvers']['frame']='launch_aligned_enu'
        initial_yaw=.7
        endpoint=np.array([4,2])+metrics.rotation(initial_yaw)@np.array([1.2,0])
        self.truth[0]['xyz_m']=[*endpoint,1]
        self.rotation=metrics.rotation(1.3)  # Deliberately different sensor/world alignment.
        result=metrics.maneuver_exposure(self.events,self.truth,self.plan,self.rotation,[4,2,0],initial_truth_yaw=initial_yaw)
        self.assertTrue(result['all_actual_targets_observed'])
        self.assertTrue(result['maneuver_frame_valid'])
        self.assertAlmostEqual(result['maneuver_endpoint_max_error_m'],0)
        np.testing.assert_allclose(result['maneuver_endpoints'][0]['target_world_xy_m'],endpoint)
        self.truth[1]['xyz_m'][1]+=.2
        result=metrics.maneuver_exposure(self.events,self.truth,self.plan,self.rotation,[4,2,0],initial_truth_yaw=initial_yaw)
        self.assertAlmostEqual(result['maneuver_endpoint_max_error_m'],.2,msg='endpoint drift must not be fitted away')

    def test_launch_aligned_frame_fails_without_finite_initial_heading(self):
        self.plan['development_maneuvers']['frame']='launch_aligned_enu'
        for initial_yaw in [None,float('nan'),float('inf')]:
            with self.subTest(initial_yaw=initial_yaw):
                result=metrics.maneuver_exposure(self.events,self.truth,self.plan,self.rotation,[4,2,0],initial_truth_yaw=initial_yaw)
                self.assertFalse(result['all_actual_targets_observed'])
                self.assertFalse(result['maneuver_frame_valid'])
                self.assertIsNone(result['maneuver_endpoint_max_error_m'])

    def test_unknown_frame_has_no_legacy_fallback(self):
        self.plan['development_maneuvers']['frame']='map'
        result=metrics.maneuver_exposure(self.events,self.truth,self.plan,self.rotation,[4,2,0],initial_truth_yaw=.7)
        self.assertFalse(result['all_actual_targets_observed'])
        self.assertFalse(result['maneuver_frame_valid'])

    def test_explicit_legacy_odom_frame_preserves_original_alignment(self):
        self.plan['development_maneuvers']['frame']='odom_enu'
        result=metrics.maneuver_exposure(self.events,self.truth,self.plan,self.rotation,[4,2,0],initial_truth_yaw=.7)
        self.assertTrue(result['all_actual_targets_observed'])
        self.assertAlmostEqual(result['maneuver_endpoint_max_error_m'],0)


class MapCadenceChecks(unittest.TestCase):
    def test_actual_header_and_wall_cadence_are_distinct(self):
        rows=[{'kind':'map','stamp_ns':int(sim*1e9),'wall_monotonic_s':wall,'valid':valid}
            for sim,wall,valid in [(1,10,True),(2,12,False),(4,16,True)]]
        rows.append({'kind':'status'})
        result=metrics.map_publication_cadence(rows)
        self.assertEqual(result['count'],3);self.assertEqual(result['valid_count'],2)
        self.assertAlmostEqual(result['sim_hz'],2/3)
        self.assertAlmostEqual(result['wall_hz'],1/3)
        self.assertAlmostEqual(result['maximum_sim_gap_s'],2)
        self.assertAlmostEqual(result['median_sim_gap_s'],1.5)

    def test_single_or_nonmonotonic_map_cannot_claim_a_frequency(self):
        self.assertIsNone(metrics.map_publication_cadence([{'kind':'map','stamp_ns':1_000_000_000,'wall_monotonic_s':1}])['sim_hz'])
        result=metrics.map_publication_cadence([{'kind':'map','stamp_ns':1_000_000_000,'wall_monotonic_s':wall} for wall in [1,2]])
        self.assertIsNone(result['sim_hz'])
        self.assertEqual(result['nonincreasing_sim_stamp_intervals'],1)


class GeometricClearanceChecks(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        self.model=self.root/'model.sdf';self.world=self.root/'world.sdf'
        self.write_model()

    def write_model(self,pose='0 0 0 0 0 0',size='.2 .4 .1'):
        self.model.write_text(f'''<sdf version="1.9"><model name="drone"><link name="base_link">
            <collision name="guard"><pose>{pose}</pose><geometry><box><size>{size}</size></box></geometry></collision>
            <visual name="not_physics"><geometry><box><size>10 10 10</size></box></geometry></visual>
            </link></model></sdf>''')

    def write_wall(self,pose='1.05 0 1 0 0 0',size='.1 2 2',name='wall_front'):
        self.world.write_text(f'''<sdf version="1.9"><world name="test"><model name="{name}"><pose>{pose}</pose>
            <link name="wall"><collision name="physical"><geometry><box><size>{size}</size></box></geometry></collision></link>
            </model></world></sdf>''')

    def test_rotated_offset_collider_corners_determine_true_radius(self):
        self.write_model(pose=f'1 0 0 0 0 {math.pi/2}',size='2 1 .1')
        # Local yaw sends half-length1 along Y; the furthest corner is(1.5,1).
        self.assertAlmostEqual(metrics.circumscribed_guard_radius(self.model),math.sqrt(3.25))

    def test_wall_clearance_uses_actual_radius_and_nearest_physical_sample(self):
        self.write_wall()
        truth=[{'sim_s':0,'xyz_m':[0,0,1]},{'sim_s':1,'xyz_m':[.6,0,1]}]
        result=metrics.geometric_guard_clearance(truth,self.world,self.model)
        self.assertTrue(result['available'])
        self.assertAlmostEqual(result['guard_circumscribed_radius_m'],math.sqrt(.05))
        self.assertAlmostEqual(result['min_center_wall_distance_m'],.4)
        self.assertAlmostEqual(result['min_guard_circle_clearance_m'],.4-math.sqrt(.05))
        self.assertEqual(result['closest_sim_s'],1)
        self.assertIn('not contact-sensor collision count',result['scope'])

    def test_corner_distance_is_euclidean_and_inside_is_conservatively_negative(self):
        self.write_wall(pose='1.1 1.1 1 0 0 0',size='.2 .2 2',name='corner_inner')
        result=metrics.geometric_guard_clearance([{'sim_s':0,'xyz_m':[0,0,1]}],self.world,self.model)
        self.assertAlmostEqual(result['min_center_wall_distance_m'],math.sqrt(2))
        result=metrics.geometric_guard_clearance([{'sim_s':0,'xyz_m':[1.1,1.1,1]}],self.world,self.model)
        self.assertEqual(result['min_center_wall_distance_m'],0)
        self.assertLess(result['min_guard_circle_clearance_m'],0)

    def test_mutable_model_is_never_substituted_for_missing_snapshot(self):
        result=metrics.geometric_guard_clearance([],self.world,self.root/'missing.sdf')
        self.assertFalse(result['available']);self.assertIn('no immutable model snapshot',result['reason'])
        result=metrics.geometric_guard_clearance([],self.world,self.model,expected_model_sha256='wrong')
        self.assertFalse(result['available']);self.assertIn('hash disagrees',result['reason'])

if __name__=='__main__':unittest.main()
