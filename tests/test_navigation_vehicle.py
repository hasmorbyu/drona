import math
from pathlib import Path
import tempfile
import unittest
from navigation.vehicle import guarded_radius
ROOT=Path(__file__).resolve().parents[1]

class VehicleFootprint(unittest.TestCase):
    def parse(self,xml):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'model.sdf';p.write_text(xml);return guarded_radius(p)
    def test_current_model_matches_independent_recorded_envelope(self):
        self.assertAlmostEqual(guarded_radius(ROOT/'simulation/phase2/models/drona_quad/model.sdf'),.21257972537598532,places=10)
    def test_link_collision_rotations_are_composed(self):
        xml='<sdf><model><link><pose>.1 0 0 0 0 1.5707963267948966</pose><collision><pose>.1 0 0 0 0 1.5707963267948966</pose><geometry><box><size>.2 .1 .1</size></box></geometry></collision></link></model></sdf>'
        self.assertAlmostEqual(self.parse(xml),math.hypot(.2,.15),places=10)
    def test_invalid_shape_or_pose_fails_closed(self):
        for body in ['<geometry><sphere><radius>.1</radius></sphere></geometry>',
                     '<pose>nan 0 0 0 0 0</pose><geometry><box><size>.1 .1 .1</size></box></geometry>',
                     '<pose>0 0 0 .2 0 0</pose><geometry><box><size>.1 .1 .1</size></box></geometry>',
                     '<geometry><box><size>-.1 .1 .1</size></box></geometry>']:
            with self.subTest(body=body),self.assertRaises(ValueError):self.parse('<sdf><model><link><collision>'+body+'</collision></link></model></sdf>')
if __name__=='__main__':unittest.main()
