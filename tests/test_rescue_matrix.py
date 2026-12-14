import json
from pathlib import Path
import tempfile
import unittest

from rescue_matrix import progress


class PhysicalProgress(unittest.TestCase):
    def evaluate(self, points):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'trajectory.jsonl'
            path.write_text(''.join(json.dumps({'xyz_m': xyz})+'\n' for xyz in points))
            return progress(path, (1., 2.))

    def test_airborne_out_and_back(self):
        result = self.evaluate([(0,2,.3), (1.5,2,1), (.04,2,1)])
        self.assertTrue(result['entered'] and result['returned'])
        self.assertEqual(result['max_displacement_m'], 1.5)

    def test_threshold_jitter_and_partial_return_are_not_rescues(self):
        result = self.evaluate([(0,2,.3), (1.004,2,1), (.999,2,1)])
        self.assertFalse(result['entered'] or result['returned'])
        result = self.evaluate([(0,2,.3), (1.4,2,1), (.7,2,1)])
        self.assertTrue(result['entered'])
        self.assertFalse(result['returned'])

    def test_wrong_side_and_landed_samples_do_not_count(self):
        result = self.evaluate([(0,2,1), (2,3,1), (2,2,.3), (0,2,1)])
        self.assertFalse(result['entered'] or result['returned'])
        result = self.evaluate([(0,2,1), (2,2,1), (0,2,.3)])
        self.assertTrue(result['entered'])
        self.assertFalse(result['returned'])
