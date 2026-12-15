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

class WallFitTests(unittest.TestCase):
    def test_oblique_wall_with_central_noise(self):
        from mapping.scan_filter import wall_returns
        step = 2*math.pi/719
        raw = [.7/math.cos(.75+j*step) for j in range(-8,9)]
        expected = raw[8]
        raw[8] -= .025
        self.assertAlmostEqual(wall_returns(raw,.12,12,step)[8],expected)
        self.assertAlmostEqual(raw[8],expected-.025)

    def test_near_object_and_missing_returns_preserved(self):
        from mapping.scan_filter import wall_returns
        for value in (.25,.91,math.inf,0):
            raw = [1.]*8+[value]+[1.]*8
            self.assertEqual(wall_returns(raw,.12,12,.009)[8],value)

    def test_flat_wall_noise_and_working_range(self):
        from mapping.scan_filter import wall_returns
        import random
        rng=random.Random(41)
        step=2*math.pi/719
        wall=[.5/math.cos(j*step) for j in range(-55,56)]
        raw=[v+rng.gauss(0,.02) for v in wall]
        fit=wall_returns(raw,.12,12,step)
        def error(scan):
            return sum((a-b)**2 for a,b in zip(scan,wall))
        self.assertLess(error(fit),error(raw))
        self.assertEqual(len(fit),len(raw))

    def test_narrow_features_on_clean_wall_and_cluster_on_noisy_wall(self):
        from mapping.scan_filter import wall_returns
        for width in range(1,7):
            raw = [1.]*31
            start = 15-width//2
            raw[start:start+width] = [.94]*width
            self.assertEqual(wall_returns(raw,.12,12,.009)[15],.94)
        raw = [1.+.02*(-1)**i for i in range(31)]
        raw[14:17] = [.94]*3
        self.assertEqual(wall_returns(raw,.12,12,.009)[15],.94)

    def test_range_misses_and_invalid_data_are_distinct(self):
        from mapping.scan_filter import mapping_ranges
        raw = [1.,math.inf,math.nan,-math.inf,0.,11.8]
        output = mapping_ranges(raw,.12,12,.009)
        self.assertGreater(output[1],11.95)
        self.assertLess(output[1],12.)
        self.assertTrue(math.isnan(output[2]))
        self.assertEqual(output[3:],raw[3:])
        self.assertEqual(raw[1],math.inf)
        self.assertEqual(mapping_ranges([math.inf]*20,.12,12,.009),[math.inf]*20)
