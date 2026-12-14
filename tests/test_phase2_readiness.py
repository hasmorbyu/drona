"""Pure first-publication convergence fixtures; no ROS or simulator state."""
import importlib.util
from pathlib import Path
import unittest

spec=importlib.util.spec_from_file_location('readiness',Path(__file__).resolve().parents[1]/'localization/readiness.py')
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class InitialReadinessChecks(unittest.TestCase):
    def observe(self,gate,source_us,counter=9,wall=None):
        return gate.observe(source_us*1000+4_000_000,source_us*1000,counter,
            source_us*1e-6 if wall is None else wall)

    def test_healthy_state_waits_for_minimum_clock_even_with_long_stability(self):
        gate=module.InitialReadiness()
        for source_us in range(2_000_000,5_000_000,100_000):
            self.assertFalse(self.observe(gate,source_us))
        self.assertTrue(self.observe(gate,5_000_000))
        self.assertAlmostEqual(gate.snapshot()['continuous_health_sim_s'],3)

    def test_late_initialization_requires_full_continuous_source_window(self):
        gate=module.InitialReadiness()
        for source_us in range(6_000_000,8_000_000,100_000):
            self.assertFalse(self.observe(gate,source_us))
        self.assertTrue(self.observe(gate,8_000_000))

    def test_observed_flow_loss_and_counter12_need_a_new_complete_window(self):
        gate=module.InitialReadiness()
        for source_us in range(2_736_000,3_945_000,10_000):
            self.assertFalse(self.observe(gate,source_us))
        gate.invalidate('optical flow fusion inactive')
        for source_us in range(4_952_000,6_952_000,10_000):
            self.assertFalse(self.observe(gate,source_us,counter=12))
        self.assertTrue(self.observe(gate,6_952_000,counter=12))
        self.assertEqual(gate.counter,12)
        self.assertEqual(gate.start_ns,4_952_000_000)

    def test_reset_counter_change_before_first_output_restarts_candidate(self):
        gate=module.InitialReadiness()
        for source_us in range(5_000_000,6_500_000,100_000):self.assertFalse(self.observe(gate,source_us))
        for source_us in range(6_500_000,8_500_000,100_000):self.assertFalse(self.observe(gate,source_us,counter=12))
        self.assertTrue(self.observe(gate,8_500_000,counter=12))

    def test_source_gap_does_not_count_absent_data_as_healthy_time(self):
        gate=module.InitialReadiness()
        self.assertFalse(self.observe(gate,5_000_000))
        self.assertFalse(self.observe(gate,6_000_000))
        self.assertEqual(gate.start_ns,6_000_000_000)
        for source_us in range(6_100_000,8_000_000,100_000):self.assertFalse(self.observe(gate,source_us))
        self.assertTrue(self.observe(gate,8_000_000))

    def test_navigation_waits_for_late_reset_and_a_complete_window(self):
        gate=module.InitialReadiness(navigation=True)
        for stamp in range(6_500_000,9_600_000,100_000):
            self.assertFalse(self.observe(gate,stamp))
        for stamp in range(9_600_000,13_600_000,100_000):
            self.assertFalse(self.observe(gate,stamp,counter=11))
        self.assertTrue(self.observe(gate,13_600_000,counter=11))

    def test_wall_gap_or_wall_clock_reversal_restarts_candidate(self):
        for next_wall in [12.,9.]:
            with self.subTest(next_wall=next_wall):
                gate=module.InitialReadiness()
                self.assertFalse(self.observe(gate,5_000_000,wall=10.))
                self.assertFalse(self.observe(gate,5_100_000,wall=next_wall))
                self.assertEqual(gate.start_ns,5_100_000_000)

    def test_stalled_or_backwards_source_stamp_is_rejected_and_clears_candidate(self):
        for source_us in [5_000_000,4_999_000]:
            with self.subTest(source_us=source_us):
                gate=module.InitialReadiness();self.observe(gate,5_000_000)
                with self.assertRaisesRegex(ValueError,'timestamp stalled/reset'):self.observe(gate,source_us)
                self.assertIsNone(gate.start_ns)

    def test_invalid_metadata_cannot_advance_initialization(self):
        gate=module.InitialReadiness();self.observe(gate,5_000_000)
        with self.assertRaisesRegex(ValueError,'invalid estimator'):
            gate.observe(5_100_000_000,5_100_000_000,9,float('nan'))
        self.assertIsNone(gate.counter)


if __name__=='__main__':unittest.main()
