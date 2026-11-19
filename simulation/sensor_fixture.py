#!/usr/bin/env python3
"""Create an evaluator-only STATIC sensor fixture, never evidence of flight.

The aircraft is bolted at 1.2 m solely for rendered sensor calibration. Moving
floor texture exercises the real image-based flow pipeline without feeding pose
to an estimator. This must never replace PX4-in-loop flight acceptance.
"""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET
from generate import add, camera, static_box, write_xml

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('--output', type=Path, required=True)
a = p.parse_args()
root = ET.parse(Path(__file__).parent/'worlds/test_chamber.sdf').getroot()
world = root.find('world')
world.set('name', 'sensor_fixture')
include = world.find('include')
include.find('pose').text = '0 0 1.2 0 0 0'
add(include, 'static', 'true')
# The target starts outside the downward cone and is moved by evaluator only.
static_box(world, 'range_target', (.8, .8, .05), (1.5, 0, .3), '.1 .3 .8 1')
view = add(world, 'model', name='evaluator_camera')
add(view, 'static', 'true')
view_link = add(view, 'link', name='link')
camera(view_link, 'overview', 'evaluator_camera', '/evaluation/overview', '/evaluation/overview_info',
       1, 1280, 720, (1.7, -1.7, 2.1, 0, .35, 2.35619449))
write_xml(a.output, root)
