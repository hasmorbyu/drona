"""Phase1 regression-harness fixtures only; no simulation/vehicle interaction."""
import contextlib
import copy
import importlib.util
import io
from pathlib import Path
import signal
import subprocess
import tempfile
import unittest
from unittest.mock import Mock, patch


spec = importlib.util.spec_from_file_location(
    'run_phase1_regression', Path(__file__).with_name('run_phase1_regression.py'))
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


class Phase1AcceptanceFixtures(unittest.TestCase):
    def setUp(self):
        self.launch = {'ros_domain': 71, 'partition': 'drona_phase1_fixture',
                       'development_baseline': 'GNSS-assisted DEVELOPMENT fixture'}
        self.truth = []
        for index in range(801):
            t = index/10
            altitude = min(1.2, max(0, (t-20)*.2)) if t < 65 else max(0, 1.2-(t-65)*.2)
            self.truth.append({'sim_s': t, 'xyz_m': [min(.4, max(0, (t-40)*.08)), 0, .075+altitude],
                               'yaw_rad': min(.5, max(0, (t-50)*.1))})
        self.physics = {'status': 'INTERRUPTED', 'role': 'EVALUATOR_ONLY fixture', 'errors': [],
                        'samples': len(self.truth), 'partition': 'drona_phase1_fixture',
                        'world': 'test_chamber', 'model': 'drona_quad_0'}
        self.sensors = {'pass': True}
        self.flight = [
            {'phase': 'takeoff_hover', 'message': {'mavpackettype': 'LOCAL_POSITION_NED', 'time_boot_ms': 20000}},
            {'phase': 'land', 'message': {'mavpackettype': 'LOCAL_POSITION_NED', 'time_boot_ms': 75000}},
            {'phase': 'land', 'wall_elapsed': 80, 'message': {'mavpackettype': 'HEARTBEAT', 'base_mode': 17}},
            {'phase': 'land', 'wall_elapsed': 80, 'message': {'mavpackettype': 'EXTENDED_SYS_STATE', 'landed_state': 1}},
            {'phase': 'land', 'message': {'mavpackettype': 'ESTIMATOR_STATUS', 'flags': 63 | 256 | 512}},
            {'phase': 'land', 'wall_elapsed': 80.1, 'result': 'PASS_PX4_FLIGHT_SEQUENCE'},
        ]

    def assess(self, pilot=0, sensors=0):
        return runner.assess_records(self.launch, self.flight, self.truth, self.physics,
                                     self.sensors, pilot, sensors)

    def test_independent_complete_fixture_satisfies_all_gates(self):
        report = self.assess()
        self.assertTrue(report['pass'], report['failed_checks'])
        self.assertEqual(report['observed']['matched_flight_position_fraction'], 1)
        self.assertAlmostEqual(report['observed']['max_physical_rise_m'], 1.2)
        self.assertIn('not GPS-denied', report['profile'])

    def test_process_exit_zero_or_success_string_alone_is_insufficient(self):
        self.assertFalse(self.assess(pilot=2)['pass'])
        self.flight[-1]['result'] = 'PASS_ESTIMATOR_PREFLIGHT'
        self.assertFalse(self.assess()['checks']['actual_completed_flight_record'])

    def test_fresh_ground_disarm_and_active_gnss_are_required(self):
        self.flight[2]['message']['base_mode'] = 145
        self.assertFalse(self.assess()['checks']['fresh_final_disarm'])
        self.flight[2]['message']['base_mode'] = 17
        self.flight[3]['wall_elapsed'] = 1
        self.assertFalse(self.assess()['checks']['fresh_final_ground'])
        self.flight[4]['message']['flags'] &= ~512
        self.assertFalse(self.assess()['checks']['gnss_aiding_observed'])

    def test_failed_sensor_probe_cannot_be_ignored(self):
        self.assertFalse(self.assess(sensors=1)['pass'])
        self.sensors['pass'] = False
        self.assertFalse(self.assess()['checks']['sensor_probe_passed'])

    def test_physical_movement_must_be_measured(self):
        for row in self.truth:
            row['xyz_m'] = [0, 0, .075]
            row['yaw_rad'] = 0
        result = self.assess()
        for check in ['physical_takeoff', 'physical_translation', 'physical_yaw']:
            self.assertFalse(result['checks'][check])

    def test_physical_return_to_ground_is_not_inferred_from_heartbeat(self):
        self.truth[-1]['xyz_m'][2] = 1
        self.assertFalse(self.assess()['checks']['physical_return_to_ground'])

    def test_truncated_or_gapped_truth_cannot_validate_a_complete_flight(self):
        complete = copy.deepcopy(self.truth)
        self.truth = complete[:301]
        self.physics['samples'] = len(self.truth)
        self.assertFalse(self.assess()['checks']['complete_flight_truth_coverage'])
        self.truth = [row for row in complete if not 39 < row['sim_s'] < 41]
        self.physics['samples'] = len(self.truth)
        self.assertFalse(self.assess()['checks']['complete_flight_truth_coverage'])

    def test_evaluator_identity_and_errors_are_verified(self):
        self.physics['partition'] = 'different_run'
        self.assertFalse(self.assess()['checks']['evaluator_identity_and_records'])
        self.physics['partition'] = self.launch['partition']
        self.physics['errors'] = ['model absent']
        self.assertFalse(self.assess()['checks']['evaluator_identity_and_records'])

    def test_reset_or_missing_truth_remains_failure(self):
        self.truth[20]['sim_s'] = self.truth[0]['sim_s']
        self.assertFalse(self.assess()['pass'])
        self.truth = []
        self.physics['samples'] = 0
        self.assertFalse(self.assess()['pass'])


class RegressionLifecycleFixtures(unittest.TestCase):
    def test_check_is_read_only_and_never_starts_a_process(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)/'no-artifacts'
            with patch.object(runner, 'prerequisite_errors', return_value=[]), \
                 patch.object(runner.subprocess, 'Popen', side_effect=AssertionError('must not launch')), \
                 contextlib.redirect_stdout(io.StringIO()):
                self.assertEqual(runner.main(['--check', '--output', str(output)]), 0)
            self.assertFalse(output.exists())

    def test_occupied_prerequisites_remain_blocked(self):
        with patch.object(runner, 'prerequisite_errors', return_value=['occupied runtime']), \
             contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(runner.main(['--check']), 2)

    def test_existing_run_or_global_evaluator_basename_is_preserved(self):
        for collision in ['run', 'evaluator']:
            with self.subTest(collision=collision), tempfile.TemporaryDirectory() as directory:
                run = Path(directory)/'run'
                evaluator = Path(directory)/'evaluator'
                (run if collision == 'run' else evaluator).mkdir()
                with self.assertRaisesRegex(ValueError, 'preserving existing evidence'):
                    runner.ensure_fresh(run, evaluator)

    def test_pilot_only_sigint_has_35_seconds_before_escalation(self):
        process = Mock()
        process.poll.return_value = None
        process.wait.side_effect = [subprocess.TimeoutExpired('owned-pilot', 35), 130]
        with patch.object(runner.os, 'killpg', side_effect=AssertionError('must not group-signal pilot')):
            code = runner.stop_owned(process, runner.PILOT_LANDING_GRACE_SECONDS)
        self.assertEqual(code, 130)
        process.send_signal.assert_called_once_with(signal.SIGINT)
        process.terminate.assert_called_once_with()
        self.assertEqual(process.wait.call_args_list[0].kwargs['timeout'], 35)
        process.kill.assert_not_called()
        self.assertLess(runner.RUN_SECONDS+runner.PILOT_LANDING_GRACE_SECONDS+8, runner.LAUNCH_SECONDS)

    def test_already_finished_owned_process_is_not_signalled(self):
        process = Mock()
        process.poll.return_value = 0
        process.wait.return_value = 0
        self.assertEqual(runner.stop_owned(process, 35), 0)
        process.send_signal.assert_not_called()
        process.terminate.assert_not_called()


if __name__ == '__main__':
    unittest.main()
