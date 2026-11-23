"""Analytic offline/yaw evidence fixtures; no simulator or control connection."""
import copy
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import unittest

spec=importlib.util.spec_from_file_location('phase2_offline_check',Path(__file__).with_name('phase2_offline_check.py'))
checker=importlib.util.module_from_spec(spec);spec.loader.exec_module(checker)


class OfflineYawChecks(unittest.TestCase):
    def setUp(self):
        self.thresholds={'maximum':{'trajectory.heading_p95_rad':.15}}
        self.plan={'purpose':'development_mapping_test','maneuvers':[
            {'enu_offset_m':[0,0],'yaw_offset_rad':offset,'dwell_s':8} for offset in checker.EXPECTED_OFFSETS]}
        self.network={'interfaces':[{'ifname':'lo'}],'routes':'','namespace':'net:[123]'}
        self.runtime={'pass':True}
        self.launch={'world':'m01_straight','world_sha256':'scene','development_maneuvers':copy.deepcopy(self.plan)}
        self.accuracy={'pass':True,'world':'m01_straight','world_sha256':'scene',
            'thresholds_sha256':hashlib.sha256(json.dumps(self.thresholds,sort_keys=True).encode()).hexdigest()}
        self.events=[{'event':'MANEUVER_COMPLETED','index':index,'source_sim_s':2.*(index+1),'enu_offset_m':[0,0]}
            for index in range(4)]
        self.truth=self.physical_truth()

    def physical_truth(self,direction=-1,prefix_count=0):
        targets=[0,*checker.EXPECTED_OFFSETS];result=[]
        for index in range(161+40*prefix_count):
            t=index*.05;motion_t=max(0,t-prefix_count*2)
            segment=min(3,int(motion_t//2));fraction=(motion_t-segment*2)/2
            offset=targets[segment]+fraction*(targets[segment+1]-targets[segment])
            result.append({'sim_s':t,'yaw_rad':checker.wrapped(.4+direction*offset)})
        return result

    def check(self):
        return checker.check_records(self.network,self.runtime,self.accuracy,self.launch,self.events,
            self.truth,self.thresholds,self.plan)

    def test_complete_offline_negative_enu_yaw_sequence_passes_without_fitting(self):
        result=self.check()
        self.assertTrue(result['pass'],result['checks'])
        self.assertAlmostEqual(result['physical_yaw']['unwrapped_span_rad'],math.pi)
        self.assertAlmostEqual(result['physical_yaw']['initial_world_yaw_rad'],.4)
        self.assertAlmostEqual(result['physical_yaw']['maximum_endpoint_wrapped_error_rad'],0)
        self.assertEqual(result['criteria']['maximum_wrapped_yaw_error_rad'],.15)

    def test_wrong_ned_to_enu_direction_fails_despite_full_span_and_return(self):
        self.truth=self.physical_truth(direction=1)
        result=self.check()
        self.assertFalse(result['pass'])
        self.assertTrue(result['checks']['physical_unwrapped_yaw_span_at_least_3rad'])
        self.assertTrue(result['checks']['physical_return_to_initial_heading'])
        self.assertFalse(result['checks']['yaw_endpoint_error_within_frozen_criterion'])

    def test_missing_or_unpaired_endpoint_cannot_claim_success(self):
        self.events.pop()
        self.assertFalse(self.check()['checks']['four_completion_records'])
        self.setUp();self.events[3]['source_sim_s']=20
        result=self.check()
        self.assertFalse(result['checks']['all_yaw_endpoints_observed'])
        self.assertFalse(result['physical_yaw']['endpoints'][-1]['paired'])

    def test_wrong_event_index_or_changed_plan_fails(self):
        self.events[2]['index']=1
        self.assertFalse(self.check()['checks']['all_yaw_endpoints_observed'])
        self.setUp();self.launch['development_maneuvers']['maneuvers'][1]['yaw_offset_rad']=0
        self.assertFalse(self.check()['checks']['prescribed_four_yaw_plan'])

    def test_bad_network_or_missing_namespace_fails(self):
        self.network['interfaces'].append({'ifname':'wlan0'})
        self.assertFalse(self.check()['checks']['loopback_only_interfaces'])
        self.setUp();self.network['routes']='default via 192.0.2.1'
        self.assertFalse(self.check()['checks']['no_external_routes'])
        self.setUp();self.network['namespace']=''
        self.assertFalse(self.check()['checks']['network_namespace_recorded'])

    def test_unpassed_runtime_accuracy_or_different_thresholds_fail(self):
        self.runtime['pass']=False
        self.assertFalse(self.check()['checks']['runtime_passed'])
        self.setUp();self.accuracy['pass']=False
        self.assertFalse(self.check()['checks']['frozen_accuracy_passed'])
        self.setUp();self.accuracy['thresholds_sha256']='different'
        self.assertFalse(self.check()['checks']['accuracy_uses_frozen_thresholds'])

    def test_stationary_or_late_physical_truth_cannot_claim_yaw_exercise(self):
        for row in self.truth:row['yaw_rad']=.4
        result=self.check();self.assertFalse(result['pass'])
        self.assertFalse(result['checks']['physical_unwrapped_yaw_span_at_least_3rad'])
        self.setUp();self.truth=self.truth[70:]
        self.assertFalse(self.check()['checks']['all_yaw_endpoints_observed'])

    def test_return_and_physical_clock_faults_remain_visible(self):
        self.truth[-1]['yaw_rad']+=.2
        self.assertFalse(self.check()['checks']['physical_return_to_initial_heading'])
        self.setUp();self.truth[1]['sim_s']=self.truth[0]['sim_s']
        self.assertFalse(self.check()['checks']['physical_heading_timestamps_valid'])

    def add_mapping_prefix(self,direction=-1):
        prefix=[{'enu_offset_m':[x,0],'yaw_offset_rad':0,'dwell_s':10} for x in [1.2,2.4,3.6,2.4,1.2,0]]
        self.plan['maneuvers']=prefix+self.plan['maneuvers']
        self.launch['development_maneuvers']=copy.deepcopy(self.plan)
        self.events=[{'event':'MANEUVER_COMPLETED','index':index,'source_sim_s':2.*(index+1),
            'enu_offset_m':row['enu_offset_m']} for index,row in enumerate(self.plan['maneuvers'])]
        self.truth=self.physical_truth(direction=direction,prefix_count=len(prefix))

    def test_complete_mapping_prefix_then_exact_four_yaw_goals_passes(self):
        self.add_mapping_prefix()
        result=self.check()
        self.assertTrue(result['pass'],result['checks'])
        self.assertEqual(result['criteria']['mapping_prefix_maneuver_count'],6)
        self.assertEqual(result['criteria']['expected_completion_records'],10)
        self.assertEqual([row['index'] for row in result['physical_yaw']['endpoints']],[6,7,8,9])
        self.assertAlmostEqual(result['physical_yaw']['maximum_endpoint_wrapped_error_rad'],0)

    def test_missing_prefix_event_or_wrong_prefix_target_is_rejected(self):
        self.add_mapping_prefix();self.events.pop(1)
        self.assertFalse(self.check()['checks']['all_completion_records'])
        self.setUp();self.add_mapping_prefix();self.events[1]['enu_offset_m']=[0,0]
        self.assertFalse(self.check()['checks']['all_completion_records_match_plan'])

    def test_prefixed_wrong_direction_or_changed_reference_still_fails(self):
        self.add_mapping_prefix(direction=1)
        self.assertFalse(self.check()['checks']['yaw_endpoint_error_within_frozen_criterion'])
        self.setUp();self.add_mapping_prefix();self.plan['maneuvers'][0]['enu_offset_m']=[.5,0]
        self.assertFalse(self.check()['checks']['prescribed_four_yaw_plan'])

    def test_mapping_prefix_cannot_hide_yaw_goal_or_unpassed_full_accuracy(self):
        self.add_mapping_prefix()
        self.plan['maneuvers'][0]['yaw_offset_rad']=.2
        self.launch['development_maneuvers']=copy.deepcopy(self.plan)
        self.assertFalse(self.check()['checks']['prescribed_four_yaw_plan'])
        self.setUp();self.add_mapping_prefix();self.accuracy['pass']=False
        self.assertFalse(self.check()['pass'])


if __name__=='__main__':unittest.main()
