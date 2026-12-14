"""Evaluator-only paired exploration replay using deterministic virtual scans.

This isolates policy decisions from vehicle dynamics. Policies receive partial
grids; the evaluator owns geometry, sensor rendering and performance scoring.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/'simulation')]
from airmouse_arenas import STEP, free_cells
from navigation.exploration import Frontier, V7
from navigation.grid import Grid
from navigation.planner import plan

RESOLUTION = .05
RADIUS = .46258


def build_truth(layout):
    cells = free_cells(layout['rooms'], layout['edges'])
    # Add temporary known physical launch staging geometry to the replay. The
    # flight SDF models the launch pad outside the arena instead.
    cells.update({(-4,-1),(-4,0)})
    scale = round(STEP/RESOLUTION)
    x0, y0 = (min(axis)*scale-2 for axis in zip(*cells))
    x1, y1 = ((max(axis)+1)*scale+2 for axis in zip(*cells))
    width, height = x1-x0, y1-y0
    values = tuple(0 if ((x+x0)//scale,(y+y0)//scale) in cells else 100
                   for y in range(height) for x in range(width))
    return dict(width=width,height=height,resolution=RESOLUTION,origin_x=x0*RESOLUTION,
                origin_y=y0*RESOLUTION,origin_yaw=0.), values


def virtual_scan(geometry, truth, observed, position):
    width, height = geometry['width'], geometry['height']
    x0, y0 = geometry['origin_x'], geometry['origin_y']
    for ray in range(360):
        direction = ray*math.tau/360
        dx, dy = math.cos(direction), math.sin(direction)
        for step in range(101):
            distance = step*RESOLUTION*.5
            x = math.floor((position[0]+distance*dx-x0)/RESOLUTION)
            y = math.floor((position[1]+distance*dy-y0)/RESOLUTION)
            if not (0 <= x < width and 0 <= y < height):
                break
            i = y*width+x
            observed[i] = truth[i]
            if truth[i] == 100:
                break


def run(layout, policy_type, max_goals):
    geometry, truth = build_truth(layout)
    observed = [-1]*len(truth)
    policy = policy_type()
    position, yaw = (0.,0.), 0.
    distance = 0.
    path_history = []
    attempts = []
    status = 'GOAL_BUDGET'
    for _ in range(max_goals):
        virtual_scan(geometry,truth,observed,position)
        payload = bytes(value+1 for value in observed)
        grid = Grid(**geometry,data=tuple(observed),revision=hashlib.sha256(payload).hexdigest())
        decision = policy.select(grid,position,yaw,RADIUS)
        attempts.append(getattr(policy,'trace',[]))
        if decision.goal is None:
            status = decision.status
            break
        goal = decision.goal
        route = plan(grid,position,goal.xy,RADIUS)
        if route.status != 'SUCCESS':
            status = 'ROUTE_RECHECK_FAILED'
            break
        for a,b in zip(route.path,route.path[1:]):
            n = max(1,math.ceil(math.dist(a,b)/.50))
            for step in range(1,n+1):
                virtual_scan(geometry,truth,observed,tuple(p+(q-p)*step/n for p,q in zip(a,b)))
        distance += route.cost_m
        position, yaw = goal.xy, goal.heading
        policy.record(goal,True)
        path_history.append({'goal_xy':position,'map_revision':goal.revision,
                             'path_m':route.cost_m,'planned_clearance_m':route.minimum_clearance_m})
    return {'algorithm':policy.version,'status':status,'goals':len(path_history),
            'distance_m':distance,'observed_free_fraction':observed.count(0)/truth.count(0),
            'goal_records':path_history,'planning_attempts':attempts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('layouts',nargs='+',type=Path)
    parser.add_argument('--max-goals', type=int, default=12)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if not 1 <= args.max_goals <= 50:
        parser.error('goal budget must be between 1 and 50')
    if args.output.exists():
        parser.error('use a fresh evidence path')
    trials, seen = [], set()
    for path in args.layouts:
        data = json.loads(path.read_text())
        topology = data['topology_sha256']
        if topology in seen:
            parser.error('duplicate topology in benchmark')
        seen.add(topology)
        trials.append({'world':data['world'],'world_sha256':data['world_sha256'],
                       'topology_sha256':topology,
                       'runs':[run(data,policy,args.max_goals) for policy in (Frontier,V7)]})
    report = {'scope':'Deterministic virtual-scan policy replay; no flight, rescue or hardware acceptance',
              'trials':trials}
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(report,stream,indent=2,allow_nan=False)
        stream.write('\n')


if __name__ == '__main__':
    main()
