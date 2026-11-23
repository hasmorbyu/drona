"""Independent physical-geometry and no-GNSS checks for Phase 2 worlds."""
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_simulation import model_bounds, pose

ROOT = Path(__file__).resolve().parents[1]
PHASE2 = ROOT/'simulation/phase2'
NAMES = ['m01_straight', 'm02_l_bend', 'm03_t_junction', 'm06_ring', 'm08_symmetric']


def actual_boxes(world):
    boxes = []
    for model in world.findall('model'):
        if model.findtext('static') != 'true' or not model.findall('link/collision'):
            continue
        position = pose(model)
        if position[3:] != [0, 0, 0]:
            raise ValueError('axis-aligned scenario evaluator requires zero wall rotation')
        local = model_bounds(model, 'collision')
        boxes.append((model.get('name'), [(lo+position[i], hi+position[i]) for i,(lo,hi) in enumerate(local)]))
    return boxes


class Phase2Scenarios(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.manifest = json.loads((PHASE2/'scenarios.json').read_text())

    def test_five_connected_distinct_geometries_and_loop(self):
        self.assertEqual(sorted(self.manifest['scenarios']), sorted(NAMES))
        shapes = []
        for name, spec in self.manifest['scenarios'].items():
            cells = set(map(tuple, spec['cells']))
            self.assertIn((0, 0), cells)
            reached = {(0, 0)}
            pending = [(0, 0)]
            while pending:
                x,y = pending.pop()
                for neighbor in [(x+1,y),(x-1,y),(x,y+1),(x,y-1)]:
                    if neighbor in cells and neighbor not in reached:
                        reached.add(neighbor); pending.append(neighbor)
            self.assertEqual(reached, cells, name)
            edges = sum((x+1,y) in cells for x,y in cells)+sum((x,y+1) in cells for x,y in cells)
            if name == 'm06_ring':
                self.assertGreaterEqual(edges, len(cells), 'M06 must contain a graph cycle')
            shapes.append(tuple(sorted(cells)))
        self.assertEqual(len(set(shapes)), 5)

    def test_worlds_exclude_gnss_and_truth_aiding(self):
        for name in NAMES:
            world = ET.parse(PHASE2/'worlds'/f'{name}.sdf').getroot().find('world')
            self.assertEqual(world.get('name'), name)
            reference=world.find('spherical_coordinates')
            self.assertIsNotNone(reference,'native magnetometer requires fixed public environment reference')
            self.assertAlmostEqual(float(reference.findtext('latitude_deg')),47.3979710577,places=7)
            self.assertAlmostEqual(float(reference.findtext('longitude_deg')),8.5461637398,places=7)
            self.assertFalse(world.findall(".//sensor[@type='navsat']"))
            plugins = [p.get('filename','').lower() for p in world.findall('plugin')]
            self.assertFalse(any(any(word in plugin for word in ['navsat', 'odometry-publisher', 'pose-publisher']) for plugin in plugins))
            self.assertTrue(any('opticalflow' in plugin for plugin in plugins))
            include = world.find('include')
            self.assertEqual(include.findtext('uri'), 'model://drona_quad')
            self.assertEqual(include.findtext('name'), 'drona_quad_0')
            self.assertEqual(pose(include), [0, 0, .32, 0, 0, 0])

    def test_no_wall_intrudes_into_free_cells_and_clear_height(self):
        cell = self.manifest['cell_clear_width_m']
        self.assertGreaterEqual(cell, 1.)
        for name,spec in self.manifest['scenarios'].items():
            world = ET.parse(PHASE2/'worlds'/f'{name}.sdf').getroot().find('world')
            boxes = actual_boxes(world)
            for label, box in boxes:
                if label in ['floor', 'ceiling_net_proxy']:
                    continue
                self.assertEqual(box[2][0], 0)
                self.assertGreaterEqual(box[2][1], 2.4384-1e-8)
                for ix,iy in spec['cells']:
                    # Positive-area wall/free intersection is invalid; touching
                    # the intended free boundary is allowed.
                    overlap = [min(box[i][1], (coordinate+.5)*cell)-max(box[i][0],(coordinate-.5)*cell)
                               for i,coordinate in enumerate([ix,iy])]
                    self.assertFalse(min(overlap)>1e-8, (name,label,ix,iy,overlap))
            solids = dict(boxes)
            self.assertAlmostEqual(solids['floor'][2][1],0)
            self.assertGreaterEqual(solids['ceiling_net_proxy'][2][0],2.4384-1e-8)
            for axis in [0,1]:
                self.assertLessEqual(solids['floor'][axis][1]-solids['floor'][axis][0],15)
                for label,box in boxes:
                    if label not in ['floor','ceiling_net_proxy']:
                        self.assertTrue(box[axis][1] <= -.3048 or box[axis][0] >= .3048 or
                            box[1-axis][1] <= -.3048 or box[1-axis][0] >= .3048,
                            f'{name} wall intersects public launch rectangle')

    def test_boundary_wall_faces_leave_full_corridor_width(self):
        cell = self.manifest['cell_clear_width_m']
        for name,spec in self.manifest['scenarios'].items():
            cells = set(map(tuple,spec['cells']))
            world = ET.parse(PHASE2/'worlds'/f'{name}.sdf').getroot().find('world')
            boxes = dict(actual_boxes(world))
            for ix,iy in cells:
                for dx,dy in [(1,0),(-1,0),(0,1),(0,-1)]:
                    if (ix+dx,iy+dy) in cells:continue
                    box = boxes[f'wall_{ix}_{iy}_{dx}_{dy}']
                    axis=0 if dx else 1; sign=dx or dy; coordinate=ix if dx else iy
                    face=box[axis][0] if sign>0 else box[axis][1]
                    self.assertAlmostEqual(abs(face-coordinate*cell),cell/2,places=7)

    def test_manifest_hashes_and_actual_texture_assets(self):
        for name,spec in self.manifest['scenarios'].items():
            path=PHASE2/'worlds'/f'{name}.sdf'
            self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(),spec['world_sha256'])
            image=PHASE2/'worlds/phase2_floor_materials/textures'/f'{name}_floor.png'
            self.assertEqual(hashlib.sha256(image.read_bytes()).hexdigest(),spec['texture']['sha256'])
            from PIL import Image
            with Image.open(image) as pixels:
                self.assertEqual(pixels.mode,'RGB')
                minimum,maximum=pixels.convert('L').getextrema()
                self.assertGreater(maximum-minimum,80,'physical texture must not be uniform')
            world=ET.parse(path).getroot().find('world')
            self.assertIn('model://phase2_floor_materials/textures/',world.findtext("model[@name='floor']/link/visual/material/pbr/metal/albedo_map"))

    def test_generator_repeat_matches_generated_assets(self):
        with tempfile.TemporaryDirectory() as temp:
            completed=subprocess.run(['python3',str(ROOT/'simulation/phase2_scenarios.py'),'--output',temp],
                capture_output=True,text=True,timeout=60)
            self.assertEqual(completed.returncode,0,completed.stderr)
            for path in Path(temp).rglob('*'):
                if path.is_file():
                    self.assertEqual(path.read_bytes(),(PHASE2/path.relative_to(temp)).read_bytes(),str(path))


if __name__ == '__main__':unittest.main()
