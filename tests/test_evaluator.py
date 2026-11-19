"""Evaluator parser tests use artificial fixtures, never physics evidence."""
import math
import unittest
from evaluate_physics import extract,metrics


class EvaluatorChecks(unittest.TestCase):
    def test_zero_protobuf_fields_and_named_model(self):
        data={'header':{'stamp':{'sec':'2','nsec':100000000}},
              'pose':[{'name':'other','orientation':{'w':1}},
                      {'name':'quad','id':12,'position':{'z':1},'orientation':{'w':1}}]}
        sample=extract(data,'quad')
        self.assertEqual(sample['xyz_m'],[0,0,1])
        self.assertEqual(sample['entity_id'],12)
        self.assertAlmostEqual(sample['sim_s'],2.1)
        with self.assertRaises(ValueError):extract(data,'missing')

    def test_invalid_quaternion_or_absent_stamp_rejected(self):
        for data in [{'pose':[{'name':'quad','orientation':{'w':1}}]},
                     {'header':{'stamp':{'sec':'2'}},'pose':[{'name':'quad','orientation':{'w':0}}]}]:
            with self.assertRaises(ValueError):extract(data,'quad')

    def test_unavailable_or_static_not_movement(self):
        self.assertFalse(metrics([])['available'])
        samples=[{'sim_s':t,'xyz_m':[0,0,0],'yaw_rad':0} for t in range(10)]
        result=metrics(samples)
        self.assertEqual(result['max_rise_m'],0)
        self.assertEqual(result['max_xy_displacement_from_first_m'],0)
        self.assertEqual(result['yaw_excursion_rad'],0)
        self.assertIsNone(result['hover_candidate'])

    def test_yaw_wrap_not_false_full_turn(self):
        samples=[{'sim_s':i,'xyz_m':[0,0,0],'yaw_rad':y} for i,y in enumerate([3.1,-3.1])]
        self.assertLess(metrics(samples)['yaw_excursion_rad'],.1)


if __name__=='__main__':unittest.main()
