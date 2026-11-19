"""Phase 1 GNSS development preflight regression from pinned PX4 semantics.

These flag fixtures exercise the gate; they are never runtime flight evidence.
"""
import importlib.util
from pathlib import Path
import unittest

SPEC = importlib.util.spec_from_file_location('drona_flight_health', Path(__file__).resolve().parents[1] / 'infra/flight_health.py')
health = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(health)


class FlightHealthChecks(unittest.TestCase):
    def test_grounded_with_real_gnss_aiding_is_not_fake_position(self):
        # The pinned EKF puts vehicle_at_rest into legacy CONST_POS(128).
        self.assertIsNone(health.estimator_health_error(959))
        self.assertIsNone(health.estimator_health_error(831))

    def test_fake_or_unassisted_position_is_rejected(self):
        for flags in [159, 63 | 128, 63 | 128 | 256]:
            with self.subTest(flags=flags):
                self.assertIsNotNone(health.estimator_health_error(flags))

    def test_each_required_estimate_and_aiding_bit_is_required(self):
        for bit in [1, 2, 4, 8, 16, 32, 256, 512]:
            with self.subTest(missing_bit=bit):
                self.assertIsNotNone(health.estimator_health_error(959 & ~bit))

    def test_innovation_or_acceleration_fault_is_rejected(self):
        for fault in [1024, 2048, 1024 | 2048]:
            with self.subTest(fault=fault):
                self.assertIsNotNone(health.estimator_health_error(959 | fault))


if __name__ == '__main__':
    unittest.main()
