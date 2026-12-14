#!/usr/bin/env python3
"""Build indicative Annexure 5-style worlds for Gazebo and evaluator use."""
import argparse
from collections import defaultdict, deque
import hashlib
import json
from pathlib import Path
import random
import xml.etree.ElementTree as ET

from generate import add, numbers, static_box, world, write_xml
from phase2_scenarios import texture

STEP = .5
WALL = .05
HEIGHT = 2.4384
PAD = .6096
PITCH = 6  # Half-metre cells between room centres.
ORIGIN = (-1.5-PAD/2, 0.)
FOUR = ((-1, 0), (1, 0), (0, -1), (0, 1))
SOURCE = 'NIDAR v2.2, Annexure 5, pp. 47–48 (indicative)'
GARMENTS = ('1 .12 .04 1','1 .57 .05 1','1 .92 .05 1','.05 .85 .28 1',
            '.04 .35 1 1','.59 .08 .94 1')


def layout(family, seed):
    if family == 'branch':
        return {(0, 0), (1, 0), (2, 0), (1, 1), (1, -1), (2, 1)}, [
            ((0, 0), (1, 0)), ((1, 0), (2, 0)), ((1, 0), (1, 1)),
            ((1, 0), (1, -1)), ((2, 0), (2, 1)),
        ]
    if family == 'loop':
        ring = [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2), (1, 2), (0, 2), (0, 1)]
        return set(ring) | {(1, 1)}, list(zip(ring, ring[1:] + ring[:1])) + [((0, 1), (1, 1))]
    rng = random.Random(seed)
    rooms = {(x, y) for x in range(4) for y in range(4)}
    remaining = rooms - {(0, 0)}
    reachable = {(0, 0)}
    edges = []
    while remaining:
        options = [(a, (a[0]+dx, a[1]+dy)) for a in sorted(reachable)
                   for dx, dy in FOUR if (a[0]+dx, a[1]+dy) in remaining]
        a, b = rng.choice(options)
        edges.append((a, b))
        reachable.add(b)
        remaining.remove(b)
    connected = {frozenset(edge) for edge in edges}
    extra = [(a, (a[0]+dx, a[1]+dy)) for a in sorted(rooms) for dx, dy in ((1, 0), (0, 1))
             if (a[0]+dx, a[1]+dy) in rooms and frozenset((a, (a[0]+dx, a[1]+dy))) not in connected]
    edges.extend(rng.sample(extra, 3))
    return rooms, edges


def free_cells(rooms, edges):
    cells = {(x*PITCH+dx, y*PITCH+dy) for x, y in rooms
             for dx in range(-2, 2) for dy in range(-2, 2)}
    for a, b in edges:
        x, y = map(min, zip(a, b))
        if a[0] != b[0]:
            cells.update((x*PITCH+dx, y*PITCH+dy) for dx in (2, 3) for dy in (-1, 0))
        else:
            cells.update((x*PITCH+dx, y*PITCH+dy) for dx in (-1, 0) for dy in (2, 3))
    cells.update({(-3, -1), (-3, 0)})
    return cells


def wall_runs(cells):
    faces = defaultdict(set)
    for x, y in cells:
        for dx, dy in FOUR:
            if (x+dx, y+dy) not in cells and (x, y, dx, dy) not in {
                (-3, -1, -1, 0), (-3, 0, -1, 0)
            }:
                if dx:
                    faces[(0, x+(dx>0), dx)].add(y)
                else:
                    faces[(1, y+(dy>0), dy)].add(x)
    for (axis, fixed, side), indices in sorted(faces.items()):
        tail = sorted(indices)
        first = prev = tail[0]
        for cell in tail[1:] + [tail[-1]+2]:
            if cell > prev+1:
                normal = fixed*STEP+side*WALL/2
                centre = (first+prev+1)*STEP/2
                length = (prev-first+1)*STEP
                if axis == 0:
                    yield (normal, centre), (WALL, length)
                else:
                    yield (centre, normal), (length, WALL)
                first = cell
            prev = cell


def validate(cells, rooms):
    if (0, 0) not in rooms or len(rooms) < 4:
        raise ValueError('launch room and at least four rooms required')
    reachable = {(-3, 0)}
    queue = deque(reachable)
    while queue:
        x, y = queue.popleft()
        for dx, dy in FOUR:
            neighbour = x+dx, y+dy
            if neighbour in cells and neighbour not in reachable:
                reachable.add(neighbour)
                queue.append(neighbour)
    if reachable != cells:
        raise ValueError('disconnected arena')
    area = [(max(axis)-min(axis)+1)*STEP+2*WALL for axis in zip(*cells)]
    if max(area) > 15:
        raise ValueError('arena footprint exceeds 15 m')
    return area


def generate(output, family, seed, survivors=0, *, geometry=None, world_name=None):
    rooms, edges = geometry or layout(family, seed)
    cells = free_cells(rooms, edges)
    arena = validate(cells, rooms)
    if not 0 <= survivors <= min(6,len(rooms)-1):
        raise ValueError('survivors need distinct rooms, excluding the entry room')
    output.mkdir(parents=True, exist_ok=False)
    name = world_name or f'airmouse_{family}_{seed}'
    sdf = world(name, (1, 1, HEIGHT))
    scene = sdf.find('world')
    for node in list(scene):
        if node.tag == 'model' or (node.tag == 'plugin' and 'navsat' in node.get('filename', '')):
            scene.remove(node)
    scene.find('include/pose').text = numbers((*ORIGIN, .32, 0., 0., 0.))
    x0, y0 = (min(axis)*STEP for axis in zip(*cells))
    x1, y1 = ((max(axis)+1)*STEP for axis in zip(*cells))
    apron = 1.1 if world_name else PAD
    cx, cy = (x0-apron+x1)/2, (y0+y1)/2
    size = (x1-x0+apron+2*WALL, y1-y0+2*WALL)
    floor = static_box(scene, 'floor', (*size, .1), (cx, cy, -.05), '1 1 1 1')
    visual = floor.find('link/visual')
    visual.find('pose').text = '0 0 0.05 0 0 0'
    geometry = visual.find('geometry')
    geometry.remove(geometry.find('box'))
    plane = add(geometry, 'plane')
    add(plane, 'normal', '0 0 1')
    add(plane, 'size', numbers(size))
    metal = add(add(visual.find('material'), 'pbr'), 'metal')
    add(metal, 'albedo_map', 'model://airmouse_floor/textures/floor.png')
    add(metal, 'roughness', 1)
    add(metal, 'metalness', 0)
    static_box(scene, 'ceiling_net_proxy', (*size, .02), (cx, cy, HEIGHT+.01), '.55 .65 .7 .35')
    for i, (center, dimensions) in enumerate(wall_runs(cells)):
        static_box(scene, f'wall_{i}', (*dimensions, HEIGHT), (*center, HEIGHT/2), '.7 .72 .76 1')
    if world_name:
        # A solid coloured plate hides the texture from the flow camera.
        # Keep the marked pad open and bound the external staging area.
        for i,(dx,dy) in enumerate(FOUR):
            sizes=(.012,PAD) if dx else (PAD,.012)
            pad=static_box(scene,f'launch_edge_{i}',(*sizes,.001),
                (ORIGIN[0]+dx*PAD/2,dy*PAD/2,.001),'.25 .6 .3 1')
            pad.find('link').remove(pad.find('link/collision'))
        static_box(scene,'wall_apron_back',(WALL,1.5,HEIGHT),
                   (x0-apron-WALL/2,0,HEIGHT/2),'.7 .72 .76 1')
        for side in [-1,1]:
            # Close the 15 cm open seams between the side panels and
            # corridor walls, outside the one metre clear opening.
            static_box(scene,f'wall_apron_return_{side}',(WALL,.2,HEIGHT),
                       (x0+WALL/2,side*.65,HEIGHT/2),'.7 .72 .76 1')
            static_box(scene,f'wall_apron_side_{side}',(apron,WALL,HEIGHT),
                       (x0-apron/2,side*.725,HEIGHT/2),'.7 .72 .76 1')
    else:
        pad = static_box(scene, 'launch_pad', (PAD, PAD, .001), (*ORIGIN, .001), '.25 .6 .3 1')
        pad.find('link').remove(pad.find('link/collision'))
    dummy_rooms = random.Random(seed).sample(sorted(rooms-{(0,0)}),survivors)
    dummy_positions = []
    for i,(x,y) in enumerate(dummy_rooms):
        xy = (x*PITCH*STEP+.5,y*PITCH*STEP+.5)
        dummy_positions.append(xy)
        static_box(scene,f'survivor_torso_{i}',(.28,.28,.60),(*xy,1.08),GARMENTS[i])
        static_box(scene,f'survivor_head_{i}',(.17,.17,.19),(*xy,1.47),'.67 .45 .32 1')
        static_box(scene,f'survivor_lower_{i}',(.24,.24,.78),(*xy,.39),'.25 .25 .25 1')
    material_model = ET.Element('model')
    add(material_model, 'name', 'AirMouse rendered floor')
    add(material_model, 'version', '1.0')
    asset = output/'airmouse_floor'
    provenance = texture(asset/'textures/floor.png', size, seed)
    write_xml(asset/'model.config', material_model)
    world_file = output/(name+'.sdf')
    write_xml(world_file, sdf)
    data = {'version': 1, 'source': SOURCE, 'family': family, 'seed': seed, 'world': name,
            'arena_m': arena, 'clear_height_m': HEIGHT, 'corridor_width_m': 1, 'room_m': [2, 2],
            'launch_size_m': PAD, 'entry_exit_xy_m': [-1.5, 0.], 'launch_xy_m': ORIGIN,
            'scoring_grid_m': 1, 'rooms': sorted(rooms), 'edges': edges,
            'simulated_dummy_xy_m': dummy_positions,
            'topology_sha256': hashlib.sha256(json.dumps(sorted(cells)).encode()).hexdigest(),
            'world_sha256': hashlib.sha256(world_file.read_bytes()).hexdigest(), 'texture': provenance}
    (output/'evaluator-layout.json').write_text(json.dumps(data, indent=2)+'\n')
    return data


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--family', choices=('branch', 'loop', 'seeded'), required=True)
    parser.add_argument('--seed', type=int, required=True)
    parser.add_argument('--survivors',type=int,default=0)
    args = parser.parse_args()
    print(json.dumps(generate(args.output, args.family, args.seed,args.survivors), indent=2))
