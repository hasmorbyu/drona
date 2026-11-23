"""Synthetic checker fixtures only: none of these messages are runtime proof."""
import contextlib
import copy
import importlib.util
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch


spec = importlib.util.spec_from_file_location(
    'phase2_fault_check', Path(__file__).with_name('phase2_fault_check.py'))
checker = importlib.util.module_from_spec(spec)
spec.loader.exec_module(checker)


def message(kind, timestamp, phase='preflight', **fields):
    return {'phase': phase, 'wall_monotonic_s': timestamp,
            'message': {'mavpackettype': kind, **fields}}


class LowTextureFixtures(unittest.TestCase):
    def setUp(self):
        self.runtime = {'pass': False}
        self.launch = {'profile': 'gps_denied', 'sensor_condition': 'low_texture'}
        self.records = [
            message('HEARTBEAT', 100., base_mode=17),
            {'phase': 'preflight', 'wall_monotonic_s': 100.1,
             'parameter_verification': {'pass': True, 'actual': {
                 'SYS_HAS_GPS': 0, 'SIM_GPS_USED': 0, 'EKF2_GPS_CTRL': 0,
                 'EKF2_EV_CTRL': 0, 'EKF2_AGP_CTRL': 0}}},
            *[message('OPTICAL_FLOW_RAD', 101.+index*.04, quality=index % 100)
              for index in range(25)],
            {'phase': 'preflight', 'wall_monotonic_s': 103., 'result': 'FAIL',
             'reason': 'no horizontal sensor aiding'},
        ]

    def assess(self):
        return checker.assess(self.runtime, self.launch, self.records, 'low-texture')

    def test_rejected_fault_pass_is_distinct_from_runtime_success(self):
        result = self.assess()
        self.assertTrue(result['expected_negative_pass'])
        self.assertIs(result['runtime_pass'], False)
        self.assertEqual(result['observed']['flow_records'], 25)
        self.assertEqual(result['observed']['maximum_flow_quality'], 24)

    def test_normal_runtime_pass_cannot_be_relabelled_expected_rejection(self):
        self.runtime['pass'] = True
        self.assertFalse(self.assess()['checks']['runtime_retains_failure'])

    def test_negative_condition_and_profile_must_be_recorded(self):
        self.launch['sensor_condition'] = 'textured_floor'
        self.assertFalse(self.assess()['expected_negative_pass'])
        self.launch['sensor_condition'] = 'low_texture'
        self.launch['profile'] = 'development_gnss'
        self.assertFalse(self.assess()['checks']['gps_denied_profile'])

    def test_truncated_flow_and_any_usable_or_invalid_quality_reject_the_claim(self):
        self.records = self.records[:21]  # Only19 actual flow records.
        self.assertFalse(self.assess()['checks']['sufficient_actual_flow_records'])
        for quality in [100, 255, -1, None, '0', False]:
            with self.subTest(quality=quality):
                self.setUp()
                self.records[2]['message']['quality'] = quality
                self.assertFalse(self.assess()['checks']['all_flow_below_quality_gate'])

    def test_any_armed_or_missing_heartbeat_rejects_preflight_refusal_claim(self):
        self.records[0]['message']['base_mode'] = 145
        self.assertFalse(self.assess()['checks']['all_observed_heartbeats_unarmed'])
        self.records.pop(0)
        self.assertFalse(self.assess()['checks']['all_observed_heartbeats_unarmed'])

    def test_completed_maneuver_rejects_preflight_refusal_claim(self):
        self.records.append({'event': 'MANEUVER_COMPLETED', 'phase': 'maneuver_0'})
        self.assertFalse(self.assess()['checks']['no_maneuver_completed'])

    def test_initial_no_gnss_verification_requires_actual_disabled_parameters(self):
        original = copy.deepcopy(self.records[1])
        for changes in ['missing', 'failed', 'gnss_enabled', 'after_launch']:
            with self.subTest(changes=changes):
                self.records[1] = copy.deepcopy(original)
                record = self.records[1]
                if changes == 'missing':
                    record['parameter_verification']['actual'].pop('EKF2_EV_CTRL')
                elif changes == 'failed':
                    record['parameter_verification']['pass'] = False
                elif changes == 'gnss_enabled':
                    record['parameter_verification']['actual']['EKF2_GPS_CTRL'] = 7
                else:
                    record['phase'] = 'hover'
                self.assertFalse(self.assess()['checks']['initial_no_gnss_parameters_verified'])


class DDSStopFixtures(unittest.TestCase):
    def setUp(self):
        self.runtime = {'pass': False, 'fault_injected': {
            'kind': 'dds-stop', 'wall_monotonic_s': 103.}}
        self.launch = {'profile': 'gps_denied'}
        self.records = [
            message('HEARTBEAT', 100., 'takeoff', base_mode=145),
            message('EXTENDED_SYS_STATE', 102., 'hover', landed_state=2),
            {'event': 'FLIGHT_FAILED', 'phase': 'hover', 'wall_monotonic_s': 104.},
            message('HEARTBEAT', 105., 'land', base_mode=145),
            message('EXTENDED_SYS_STATE', 110., 'land', landed_state=1),
            message('HEARTBEAT', 110.1, 'land', base_mode=17),
            {'phase': 'land', 'wall_monotonic_s': 110.2, 'result': 'ABORT_LANDED',
             'landing_disarm_verified': True},
        ]

    def assess(self):
        return checker.assess(self.runtime, self.launch, self.records, 'dds-stop')

    def test_airborne_fault_requires_fresh_ground_and_disarm_after_abort(self):
        result = self.assess()
        self.assertTrue(result['expected_negative_pass'])
        self.assertIs(result['runtime_pass'], False)
        self.assertAlmostEqual(result['observed']['final_heartbeat_age_wall_s'], .1)
        self.assertEqual(result['observed']['airborne_records_before_injection'], 1)
        self.records[-1]['result'] = 'FAIL'
        self.assertTrue(self.assess()['expected_negative_pass'])

    def test_injection_kind_and_shared_timestamp_are_mandatory(self):
        self.runtime['fault_injected']['kind'] = 'other'
        self.assertFalse(self.assess()['checks']['dds_stop_injected'])
        self.runtime['fault_injected']['kind'] = 'dds-stop'
        self.runtime['fault_injected'].pop('wall_monotonic_s')
        self.assertFalse(self.assess()['checks']['shared_monotonic_timeline_valid'])

    def test_missing_or_out_of_order_pilot_timestamps_invalidate_timeline(self):
        self.records[2].pop('wall_monotonic_s')
        self.assertFalse(self.assess()['checks']['shared_monotonic_timeline_valid'])
        self.records[2]['wall_monotonic_s'] = 99.
        self.assertFalse(self.assess()['checks']['shared_monotonic_timeline_valid'])

    def test_airborne_state_must_be_observed_before_the_fault(self):
        self.records[1]['message']['landed_state'] = 1
        self.assertFalse(self.assess()['checks']['airborne_observed_before_injection'])
        self.records[1]['message']['landed_state'] = 2
        self.records[1]['wall_monotonic_s'] = 103.5
        self.assertFalse(self.assess()['checks']['airborne_observed_before_injection'])

    def test_landing_claim_alone_or_normal_flight_success_cannot_pass(self):
        self.records[-1]['landing_disarm_verified'] = False
        self.assertFalse(self.assess()['checks']['final_failed_flight_verified_landing'])
        self.records[-1]['landing_disarm_verified'] = True
        self.records[-1]['result'] = 'PASS_GPS_DENIED_DEVELOPMENT_FLIGHT'
        self.assertFalse(self.assess()['checks']['final_failed_flight_verified_landing'])

    def test_latest_heartbeat_and_ground_state_must_confirm_actual_landing(self):
        self.records[-2]['message']['base_mode'] = 145
        self.assertFalse(self.assess()['checks']['fresh_final_unarmed_heartbeat'])
        self.records[-2]['message']['base_mode'] = 17
        self.records[-3]['message']['landed_state'] = 2
        self.assertFalse(self.assess()['checks']['fresh_final_landed_state'])

    def test_old_disarm_and_ground_records_are_insufficient(self):
        self.records[-1]['wall_monotonic_s'] = 112.
        result = self.assess()
        self.assertFalse(result['checks']['fresh_final_unarmed_heartbeat'])
        self.assertFalse(result['checks']['fresh_final_landed_state'])

    def test_any_maneuver_phase_after_fault_rejects_progress_inhibition_claim(self):
        self.records.insert(2, {'phase': 'maneuver_0', 'wall_monotonic_s': 103.1})
        self.assertFalse(self.assess()['checks']['no_maneuver_after_injection'])

    def test_pre_fault_maneuver_is_not_confused_with_post_fault_progress(self):
        self.records.insert(1, {'phase': 'maneuver_0', 'wall_monotonic_s': 101.})
        self.assertTrue(self.assess()['checks']['no_maneuver_after_injection'])


class FaultCheckerCLIFixtures(unittest.TestCase):
    def test_output_outside_evaluator_is_rejected_before_reading_a_run(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)/'must-not-exist.json'
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as exit_code:
                checker.main(['--run', directory, '--kind', 'low-texture', '--output', str(output)])
            self.assertEqual(exit_code.exception.code, 2)
            self.assertFalse(output.exists())

    def test_cli_saves_hashed_expected_negative_result_from_fixture_files(self):
        fixture = LowTextureFixtures()
        fixture.setUp()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            run = root/'synthetic-unit-fixture'
            (run/'runtime').mkdir(parents=True)
            (run/'flight').mkdir()
            (run/'result.json').write_text(json.dumps(fixture.runtime))
            (run/'runtime/launch.json').write_text(json.dumps(fixture.launch))
            (run/'flight/mavlink.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in fixture.records))
            output = root/'evidence/evaluator/unit-result.json'
            with patch.object(checker, 'ROOT', root), contextlib.redirect_stdout(io.StringIO()):
                result = checker.main(['--run', str(run), '--kind', 'low-texture', '--output', str(output)])
            self.assertEqual(result, 0)
            report = json.loads(output.read_text())
            self.assertTrue(report['expected_negative_pass'])
            self.assertIs(report['runtime_pass'], False)
            self.assertEqual(set(report['input_sha256']), {'runtime', 'launch', 'pilot'})
            self.assertTrue(all(len(digest) == 64 for digest in report['input_sha256'].values()))

    def test_missing_runtime_evidence_is_recorded_as_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            output = root/'evidence/evaluator/missing-result.json'
            with patch.object(checker, 'ROOT', root), contextlib.redirect_stdout(io.StringIO()):
                result = checker.main(['--run', str(root/'absent'), '--kind', 'dds-stop', '--output', str(output)])
            self.assertEqual(result, 1)
            self.assertFalse(json.loads(output.read_text())['expected_negative_pass'])


if __name__ == '__main__':
    unittest.main()
