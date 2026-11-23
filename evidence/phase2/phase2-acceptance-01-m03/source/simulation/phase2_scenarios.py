#!/usr/bin/env python3
"""Generate Phase 2 development sensor/mapping scenarios, never operational maps.

Geometry and this manifest are simulator/evaluator-only. No controller or mapping
adapter may import them. Explicit test flights are developer-operated component
checks, not competition navigation or seed-derived autonomy.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import random
import zlib
import xml.etree.ElementTree as ET

from PIL import Image
from generate import add, static_box, world, write_xml

ROOT = Path(__file__).resolve().parent
CELL = 1.2
WALL = .1
HEIGHT = 2.4384
SCENARIOS = {
    'm01_straight': {'id': 'M01', 'description': 'Straight corridor', 'cells': [(x, 0) for x in range(4)]},
    'm02_l_bend': {'id': 'M02', 'description': 'L bend', 'cells': [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)]},
    'm03_t_junction': {'id': 'M03', 'description': 'T junction', 'cells': [(0, 0), (1, 0), (2, 0), (2, -2), (2, -1), (2, 1), (2, 2)]},
    'm06_ring': {'id': 'M06', 'description': 'Rectangular loop', 'cells': [(x, y) for x in range(4) for y in range(3) if x in (0, 3) or y in (0, 2)]},
    'm08_symmetric': {'id': 'M08', 'description': 'Repeated symmetric side corridors', 'cells': sorted(set([(x, 0) for x in range(5)] + [(x, y) for x in (1, 3) for y in (-2, -1, 1, 2)]))},
}


def bounds(cells):
    return [min(x for x, _ in cells)*CELL-CELL/2, max(x for x, _ in cells)*CELL+CELL/2,
            min(y for _, y in cells)*CELL-CELL/2, max(y for _, y in cells)*CELL+CELL/2]


def wall_boxes(cells):
    """Place walls outside free-cell interiors, leaving exactly CELL clear width."""
    occupied = set(map(tuple, cells))
    walls = []
    for ix, iy in sorted(occupied):
        for dx, dy in [(1, 0), (-1, 0), (0, 1), (0, -1)]:
            if (ix+dx, iy+dy) in occupied:
                continue
            center = [ix*CELL+dx*(CELL+WALL)/2, iy*CELL+dy*(CELL+WALL)/2, HEIGHT/2]
            size = [WALL, CELL, HEIGHT] if dx else [CELL, WALL, HEIGHT]
            walls.append({'name': f'wall_{ix}_{iy}_{dx}_{dy}', 'center': center, 'size': size})
    # Close convex outer corners without extending a wall into a diagonally
    # adjacent free cell at a bend or junction.
    for ix, iy in sorted(occupied):
        for dx, dy in [(1, 1), (1, -1), (-1, 1), (-1, -1)]:
            if any(neighbor in occupied for neighbor in [(ix+dx, iy), (ix, iy+dy), (ix+dx, iy+dy)]):
                continue
            walls.append({'name': f'corner_{ix}_{iy}_{dx}_{dy}',
                'center': [ix*CELL+dx*(CELL+WALL)/2, iy*CELL+dy*(CELL+WALL)/2, HEIGHT/2],
                'size': [WALL, WALL, HEIGHT]})
    return walls


def texture(path, size_m, seed):
    """Actual textured-floor albedo, including 2.5mm and 1–20cm marks.

    This is the favourable textured-floor condition, not a promise that an
    optical sensor works on every competition floor. Low texture is tested
    separately and must inhibit flight when measurements are unusable.
    """
    pixels_per_m = 400
    size = tuple(max(1, round(value*pixels_per_m)) for value in size_m)
    rng = random.Random(seed)
    layers = []
    for density in [pixels_per_m, 80, 20, 5]:
        shape = tuple(max(1, round(value*density)) for value in size_m)
        data = bytes(rng.randrange(16, 241) for _ in range(shape[0]*shape[1]))
        layer = Image.frombytes('L', shape, data).resize(size, Image.Resampling.NEAREST)
        layers.append(layer)
    result = layers[0]
    cumulative = .55
    for layer, weight in zip(layers[1:], [.25, .15, .05]):
        result = Image.blend(result, layer, weight/(cumulative+weight))
        cumulative += weight
    path.parent.mkdir(parents=True, exist_ok=True)
    result.convert('RGB').save(path, optimize=True)
    return {'pixels_per_m': pixels_per_m, 'size_px': size, 'seed': seed,
            'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}


def make_world(name, spec, texture_name):
    cells = spec['cells']
    xmin, xmax, ymin, ymax = bounds(cells)
    width, length = xmax-xmin, ymax-ymin
    sdf = world(name, (width, length, HEIGHT))
    scene = sdf.find('world')
    scene.find('include/pose').text='0 0 0.32 0 0 0'
    # Phase1 helper supplies tested systems/lighting, but its NavSat path and
    # centered geometry are inappropriate here. Retain the fixed public geodetic
    # reference solely because the native magnetometer system requires it.
    # No NavSat sensor/system or GNSS measurement exists.
    for item in list(scene):
        if item.tag == 'plugin' and 'navsat' in item.get('filename', '').lower():
            scene.remove(item)
        elif item.tag == 'model' and (item.get('name', '').startswith('wall_') or item.get('name') in ('floor', 'floor_texture', 'ceiling_net_proxy', 'sensor_target')):
            scene.remove(item)
    center = ((xmin+xmax)/2, (ymin+ymax)/2)
    floor = static_box(scene, 'floor', (width+2*WALL, length+2*WALL, .1), (*center, -.05), '1 1 1 1')
    # Plane UVs preserve the two-dimensional floor texture. Box UV mapping on
    # the thin collider stretched one texture axis in the actual rendered view.
    visual = floor.find('link/visual')
    visual.find('pose').text = '0 0 0.05 0 0 0'
    geometry = visual.find('geometry')
    geometry.remove(geometry.find('box'))
    plane = add(geometry, 'plane')
    add(plane, 'normal', '0 0 1')
    add(plane, 'size', f'{width+2*WALL} {length+2*WALL}')
    material = floor.find('link/visual/material')
    pbr = add(add(material, 'pbr'), 'metal')
    add(pbr, 'albedo_map', 'model://phase2_floor_materials/textures/'+texture_name)
    add(pbr, 'roughness', 1)
    add(pbr, 'metalness', 0)
    static_box(scene, 'ceiling_net_proxy', (width+2*WALL, length+2*WALL, .02), (*center, HEIGHT+.01), '.55 .65 .7 .35')
    for box in wall_boxes(cells):
        static_box(scene, box['name'], box['size'], box['center'], '.7 .72 .76 1')
    return sdf


def generate(output):
    world_dir = output/'worlds'
    material_dir = world_dir/'phase2_floor_materials'
    material_dir.mkdir(parents=True, exist_ok=True)
    config = ET.Element('model')
    add(config, 'name', 'Phase2 physical floor textures')
    add(config, 'version', '0.1.0')
    add(config, 'description', 'Static visible texture for simulated optical sensing; evaluator-only asset source.')
    write_xml(material_dir/'model.config', config)
    manifest = {'version': '0.1.0', 'scope': 'Phase2 development component scenarios; simulator/evaluator only',
                'truth_consumers': ['Gazebo', 'independent evaluator'], 'operational_consumers_forbidden': ['localization', 'mapping', 'flight control'],
                'public_magnetic_environment_reference': {'latitude_deg':47.397971057728974,'longitude_deg':8.546163739800146,'elevation_m':0,'purpose':'native magnetometer environment only; no GNSS sensing'},
                'cell_clear_width_m': CELL, 'wall_thickness_m': WALL, 'clear_height_m': HEIGHT,
                'launch_size_m': .6096, 'spawn_xyz_m': [0, 0, .32],
                'model': 'drona_quad', 'instance': 'drona_quad_0',
                'resource_paths_required': ['simulation/phase2/models', 'simulation/phase2/worlds'], 'scenarios': {}}
    for name, spec in SCENARIOS.items():
        extent = bounds(spec['cells'])
        size_m = [extent[1]-extent[0]+2*WALL, extent[3]-extent[2]+2*WALL]
        texture_name = name+'_floor.png'
        tex = texture(material_dir/'textures'/texture_name, size_m, 71+zlib.crc32(name.encode()))
        path = world_dir/(name+'.sdf')
        write_xml(path, make_world(name, spec, texture_name))
        manifest['scenarios'][name] = {**spec, 'bounds_xy_m': extent,
            'wall_boxes': wall_boxes(spec['cells']), 'texture': tex,
            'world_sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
    (output/'scenarios.json').write_text(json.dumps(manifest, indent=2)+'\n')
    return manifest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'phase2')
    args = parser.parse_args()
    generate(args.output)
