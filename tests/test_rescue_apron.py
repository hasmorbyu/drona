"""Simulator geometry only. Check launch scan support independently of SLAM."""
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'simulation'))
import rescue_suite
from airmouse_arenas import ORIGIN


def wall_boxes(path):
    for model in ElementTree.parse(path).findall('world/model'):
        if model.get('name').startswith('wall_'):
            x, y, *_ = map(float, model.findtext('pose').split())
            w, h, _ = map(float, model.findtext('link/collision/geometry/box/size').split())
            yield (x-w/2, x+w/2), (y-h/2, y+h/2)


def hit(box, heading):
    near, far = 0., 12.
    for bounds, origin, direction in zip(box, ORIGIN, (math.cos(heading),math.sin(heading))):
        if abs(direction) < 1e-10:
            if not bounds[0] <= origin <= bounds[1]:
                return False
            continue
        a,b = sorted((edge-origin)/direction for edge in bounds)
        near,far = max(near,a),min(far,b)
    return near <= far


def open_beams(path):
    boxes = list(wall_boxes(path))
    return [i for i in range(720) if not any(
        hit(box, -math.pi+2*math.pi*i/719) for box in boxes)]


class RescueApron(unittest.TestCase):
    @patch('airmouse_arenas.texture',return_value={})
    def test_launch_seams_and_clear_opening(self, texture):
        with tempfile.TemporaryDirectory() as work:
            for n in range(1,16):
                info = rescue_suite.build(Path(work),n)
                world = info['world']
                path = Path(work)/world/(world+'.sdf')
                with self.subTest(world=world):
                    # Side and rear rays must not escape around the apron.
                    self.assertFalse([i for i in open_beams(path)
                                      if abs(i-359.5)>90])
                    for (left,right),(bottom,top) in wall_boxes(path):
                        if left <= -1.49 <= right:
                            self.assertTrue(bottom >= .5 or top <= -.5)
