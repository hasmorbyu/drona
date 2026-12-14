"""Regression checks for the SLAM-only scan stream."""
from array import array
import math
import unittest

from mapping.scan_filter import denoise


class ScanFilterTests(unittest.TestCase):
    def test_noise_reduced_without_changing_raw_message(self):
        raw = array('f', [1, 1, 1, .98, 1, 1, 1])
        self.assertEqual(denoise(raw, .12, 12), [1]*7)
        self.assertAlmostEqual(raw[3], .98)

    def test_edges_and_close_targets_preserved(self):
        for value in (.2, .95, 1.3, math.inf, 0):
            raw = [1]*3+[value]+[1]*3
            self.assertEqual(denoise(raw, .12, 12), raw)

    def test_invalid_neighbour_prevents_smoothing(self):
        raw = [1, math.nan, 1, .98, 1, 1, 1]
        self.assertEqual(denoise(raw, .12, 12)[3], .98)
