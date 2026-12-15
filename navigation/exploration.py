"""Online exploration policies consuming only sensor-derived occupancy."""
from collections import deque
from dataclasses import dataclass, field
import math
import time

from .grid import Grid
from .planner import plan

CARDINAL = ((1, 0), (0, 1), (-1, 0), (0, -1))


@dataclass(frozen=True)
class ExplorationGoal:
    xy: tuple[float, float]
    heading: float
    revision: str
    reason: str
    score: float
    path: tuple = ()


@dataclass(frozen=True)
class ExplorationDecision:
    status: str
    goal: ExplorationGoal | None = None


@dataclass(frozen=True)
class Viewpoint:
    xy: tuple[float, float]
    heading: float
    cells: int
    clearance: float


def frontier_clusters(grid):
    """Group free grid cells adjacent to explicit unknown space."""
    width, values = grid.width, grid.data
    last_row = len(values) - width
    boundary = set()
    for index, value in enumerate(values):
        if 0 <= value < 50:
            x = index % width
            if ((x and values[index-1] < 0)
                    or (x+1 < width and values[index+1] < 0)
                    or (index >= width and values[index-width] < 0)
                    or (index < last_row and values[index+width] < 0)):
                boundary.add((x, index//width))
    # Preserve lexicographic root order without a full scan per cluster.
    for first in sorted(boundary):
        if first not in boundary:
            continue
        boundary.remove(first)
        cluster, queue = [first], deque([first])
        while queue:
            x, y = queue.popleft()
            for dx, dy in CARDINAL:
                neighbour = x+dx, y+dy
                if neighbour in boundary:
                    boundary.remove(neighbour)
                    cluster.append(neighbour)
                    queue.append(neighbour)
        yield cluster


def centred_view(grid, candidate):
    """Keep the observation near the frontier but off its clearance boundary."""
    ix, iy = grid.world_to_cell(*candidate.xy)
    best = candidate
    for dx, dy in CARDINAL:
        for offset in (1, 2):
            x, y = ix+offset*dx, iy+offset*dy
            if 0 <= x < grid.width and 0 <= y < grid.height:
                clearance = grid.cell_clearance(x,y)
                if clearance > best.clearance+1e-6:
                    best = Viewpoint(grid.cell_to_world(x,y), candidate.heading,
                                     candidate.cells, clearance)
    return best


def viewpoints(grid, position, radius):
    distance_cells = math.ceil((radius+.08)/grid.resolution)
    for cluster in frontier_clusters(grid):
        candidates = []
        ordered = sorted(cluster)
        stride = max(1, len(ordered)//12)
        for x, y in ordered[::stride]:
            frontier = grid.cell_to_world(x,y)
            for dx, dy in CARDINAL:
                candidate = x+distance_cells*dx, y+distance_cells*dy
                if not (0 <= candidate[0] < grid.width and 0 <= candidate[1] < grid.height):
                    continue
                xy = grid.cell_to_world(*candidate)
                if math.dist(position, xy) < .10:
                    continue
                clearance = grid.cell_clearance(*candidate)
                if clearance > radius+1e-9:
                    heading = math.atan2(frontier[1]-xy[1], frontier[0]-xy[0])
                    candidates.append(Viewpoint(xy, heading, len(cluster), clearance))
        if candidates:
            best = min(candidates, key=lambda c: (-min(radius+.10,c.clearance),
                                                  math.dist(position,c.xy), c.xy))
            best = centred_view(grid,best)
            if math.dist(position,best.xy) >= .15:
                yield best


def observation_steps(grid, position, radius, history):
    """Approach unresolved space from a locally reachable observation pose."""
    boundaries = [grid.cell_to_world(*cluster[len(cluster)//2])
                  for cluster in frontier_clusters(grid)]
    if not boundaries:
        return
    for i in range(16):
        angle = i*math.pi/8
        dx,dy = math.cos(angle),math.sin(angle)
        forward = [(x-position[0],y-position[1]) for x,y in boundaries
                   if (x-position[0])*dx+(y-position[1])*dy > .25
                   and abs((x-position[0])*dy-(y-position[1])*dx)<1.]
        if not forward:
            continue
        for distance in (.65,.50,.35,.20):
            point = position[0]+dx*distance, position[1]+dy*distance
            if any(math.dist(point, prior)<.18 for prior,_ in history):
                continue
            clearance = grid.clearance(*point)
            if clearance > radius+.01 and grid.segment_clear(position,point,radius):
                yield Viewpoint(point,angle,len(forward),clearance)
                break


def safe_step(grid, start, goal, radius, *, max_step=.62):
    """Choose a short, visible step with extra headroom near turns."""
    distance = math.dist(start,goal)
    direction = math.atan2(goal[1]-start[1],goal[0]-start[0])
    options = []
    for offset in (0,1,-1,2,-2,3,-3,4,-4,5,-5):
        angle = direction + offset*math.pi/12
        for length in dict.fromkeys((min(max_step,distance),.62,.45,.30,.20)):
            if length > distance:
                continue
            xy = start[0]+length*math.cos(angle), start[1]+length*math.sin(angle)
            progress = distance-math.dist(xy,goal)
            if progress < .08 or not grid.segment_clear(start,xy,radius):
                continue
            # A spacious endpoint can still cut a doorway corner. Rank
            # clearance through the approach after validating the full
            # sweep. Exclude the common start only from the ranking.
            mid = (start[0]+.25*(xy[0]-start[0]),start[1]+.25*(xy[1]-start[1]))
            spare = grid.segment_clearance(mid,xy)-radius
            options.append((progress+4*min(.12,spare),xy))
    if not options:
        return None
    target = max(options)[1]
    if grid.segment_clearance(start,target) >= radius+.06:
        return target
    # A 15 degree heading step skips the centre of narrow passages.
    # Refine across the corridor, checking the entire swept segment.
    length = math.dist(start,target)
    nx,ny = (start[1]-target[1])/length,(target[0]-start[0])/length
    best = None
    for index in range(-6,7):
        shift = index*min(.006,grid.resolution/4)
        xy = target[0]+shift*nx,target[1]+shift*ny
        if distance-math.dist(xy,goal) < .08:
            continue
        minimum = grid.segment_clearance(start,xy,cutoff=radius)
        if minimum <= radius:
            continue
        clearance = grid.clearance(*xy)
        mid = (start[0]+.25*(xy[0]-start[0]),start[1]+.25*(xy[1]-start[1]))
        rank = (minimum,grid.segment_clearance(mid,xy),clearance,-abs(shift))
        if best is None or rank>best[0]:
            best = rank,xy
    return best[1] if best else target


def crossing_endpoint(grid, start, target, radius, envelope):
    """Avoid stopping in a throat if the same heading opens into free space."""
    distance = math.dist(start,target)
    if distance < .2 or grid.clearance(*target) >= radius+.07:
        return target
    centre,limit = envelope
    dx,dy = (target[0]-start[0])/distance,(target[1]-start[1])/distance
    # No turn or unknown space is inferred beyond the requested viewpoint.
    # A short step can end inside a passage. Look for room on the far
    # side, checking every complete sweep from the actual position.
    for extra in (.2,.4,.6,.8,1.,1.2,1.4):
        if distance+extra > 2.7:
            break
        x,y = target[0]+dx*extra,target[1]+dy*extra
        for shift in (0.,.012,-.012,.024,-.024,.036,-.036,.048,-.048,.06,-.06,.084,-.084,.108,-.108):
            end = x-dy*shift,y+dx*shift
            if (math.dist(centre,end) <= limit and grid.clearance(*end) >= radius+.07
                    and grid.segment_clear(start,end,radius)):
                return end
    return target


class Frontier:
    version = 'frontier-v4'

    def __init__(self):
        self.attempted = deque(maxlen=12)
        self.envelope = None

    def within_envelope(self, point):
        if self.envelope is None:
            return True
        centre, limit = self.envelope
        return math.dist(centre,point) <= limit

    def score(self, candidate, length, radius):
        # Bounded gain and risk terms so units cannot dominate by grid scale.
        return min(candidate.cells/32, 1.) - .10*length - .04/max(candidate.clearance-radius, .025)

    def candidates(self, position, yaw, grid, options):
        return sorted(options, key=lambda c: (-self.score(c, math.dist(position,c.xy), 0), c.xy))

    def record(self, goal, reached):
        self.attempted.append((goal.xy, reached))

    def record_stop(self, goal, position, tolerance):
        """Remember a real observation without closing a distant V7 branch."""
        if math.dist(goal.xy,position) <= tolerance:
            self.record(goal,True)
        else:
            self.attempted.append((tuple(position), True))

    def select(self, grid: Grid, position, yaw, radius):
        began = time.monotonic()
        self.trace = []
        if grid.clearance(*position) <= radius:
            return ExplorationDecision('DEGRADED')
        options = [v for v in viewpoints(grid, position, radius)
                   if self.within_envelope(v.xy) and all(math.dist(v.xy,xy) > (.25 if reached else .15)
                          for xy,reached in self.attempted)]
        remote_options = bool(options)
        if not options:
            options = [v for v in observation_steps(grid,position,radius,self.attempted)
                       if self.within_envelope(v.xy)]
        candidates = self.candidates(position, yaw, grid, options)
        deadline = began+1.45
        # Adjacent frontier fragments often request nearly identical A*
        # searches. Give spatially distinct candidates the first pass.
        pending = deque()
        nearby = []
        for candidate in candidates:
            if any(math.dist(candidate.xy,other.xy)<.15 for other in pending):
                nearby.append(candidate)
            else:
                pending.append(candidate)
        pending.extend(nearby)
        search_until = deadline-(.25 if remote_options else 0.)
        best = None
        retry = []
        while pending or retry:
            if not pending:
                if best:
                    break
                pending.extend(retry)
                retry.clear()
            remaining = search_until-time.monotonic()
            if remaining < .01:
                break
            candidate = pending.popleft()
            route = plan(grid, position, candidate.xy, radius, timeout_s=min(.2,remaining),
                             prioritize_progress=self.envelope is not None)
            self.trace.append((candidate.xy,route.status,route.elapsed_s))
            if route.status == 'TIMEOUT' and sum(x[0]==candidate.xy for x in self.trace)<(4 if remote_options else 5):
                retry.append(candidate)
            if route.status != 'SUCCESS' or not all(map(self.within_envelope,route.path)):
                continue
            score = self.score(candidate, route.cost_m, radius)
            goal = ExplorationGoal(candidate.xy,candidate.heading,grid.revision,
                                   self.version,score,route.path)
            if best is None or goal.score > best.score:
                best = goal
            if isinstance(self,V7) or len(self.trace)>=6:
                break
        if best is not None:
            return ExplorationDecision('RUNNING',best)
        incomplete = bool(pending or retry or any(t[1]=='TIMEOUT' for t in self.trace))
        # A valid distant viewpoint may be disconnected. Try short, visible
        # steps before declaring the entire neighbourhood inaccessible.
        if remote_options:
            for candidate in observation_steps(grid,position,radius,self.attempted):
                if not self.within_envelope(candidate.xy):
                    continue
                remaining = deadline-time.monotonic()
                if remaining < .01:
                    return ExplorationDecision('PLANNING_TIMEOUT')
                route = plan(grid,position,candidate.xy,radius,timeout_s=min(.2,remaining),
                             prioritize_progress=self.envelope is not None)
                self.trace.append((candidate.xy,route.status,route.elapsed_s))
                if route.status == 'TIMEOUT':
                    return ExplorationDecision('PLANNING_TIMEOUT')
                if route.status == 'SUCCESS' and all(map(self.within_envelope,route.path)):
                    return ExplorationDecision('RUNNING',ExplorationGoal(
                        candidate.xy,candidate.heading,grid.revision,self.version,
                        self.score(candidate,route.cost_m,radius),route.path))
        if incomplete:
            return ExplorationDecision('PLANNING_TIMEOUT')
        status = 'NO_SAFE_GOAL' if any(frontier_clusters(grid)) else 'EXHAUSTED'
        return ExplorationDecision(status)


@dataclass
class Node:
    xy: tuple[float,float]
    branches: tuple[bool,...]
    visited: set = field(default_factory=set)
    edges: dict = field(default_factory=dict)


class V7(Frontier):
    """Node-based policy with persistent left/right/straight-first state."""
    version = 'v7-v4'
    priorities = {'LFS': (1, -1, 0, 2), 'RFS': (-1, 1, 0, 2), 'SFS': (0, 1, -1, 2)}

    def __init__(self):
        super().__init__()
        self.mode = 'LFS'
        self.nodes = []
        self.active = None
        self.reference_yaw = 0.
        self.last_decision = None
        self.view_radius = 0.

    @staticmethod
    def branch(position, xy, yaw):
        direction = math.atan2(xy[1]-position[1], xy[0]-position[0])-yaw
        return (0, 1, 2, -1)[round(direction/(math.pi/2))%4]

    def register_node(self, position, grid, radius):
        branches = tuple(grid.segment_clear(position,
                         (position[0]+dx*.55, position[1]+dy*.55), radius)
                         for dx, dy in CARDINAL)
        indices = tuple(i for i, present in enumerate(branches) if present)
        if len(indices) == 2 and (indices[0]+2)%4 == indices[1]:
            return
        if self.active is not None and math.dist(position, self.nodes[self.active].xy) < .30:
            return
        matches = [i for i,n in enumerate(self.nodes)
                   if math.dist(position,n.xy) < .30 and n.branches == branches]
        if len(matches) > 1:
            return
        previous = self.active
        if matches:
            self.active = matches[0]
        else:
            self.active = len(self.nodes)
            self.nodes.append(Node(position,branches))
            if self.mode == 'SFS':
                self.mode = 'LFS'
        if previous is not None and previous != self.active:
            old = self.nodes[previous]
            new = self.nodes[self.active]
            heading = math.atan2(new.xy[1]-old.xy[1],new.xy[0]-old.xy[0])
            old.edges[self.active] = heading
            new.edges[previous] = math.remainder(heading+math.pi, 2*math.pi)
            self.reference_yaw = heading

    def candidates(self, position, yaw, grid, options):
        reference = self.reference_yaw
        visited = self.nodes[self.active].visited if self.active is not None else set()
        fresh = [c for c in options if self.branch(position,c.xy,reference) not in visited]
        # Repeated polling of an unchanged map cannot advance the controller.
        key = (grid.revision, self.active, tuple(self.attempted))
        if not fresh and self.last_decision != key:
            self.last_decision = key
            self.mode = {'LFS': 'RFS', 'RFS': 'SFS', 'SFS': 'SFS'}[self.mode]
        order = self.priorities[self.mode]
        # Visited directions remain available for A* backtracking to a
        # remote unresolved branch when preferred goals are unreachable.
        return sorted(options, key=lambda c: (c not in fresh, order.index(self.branch(position,c.xy,reference)),
                                                       c.clearance < self.view_radius + .08,
                                                       math.dist(position,c.xy),c.xy))

    def score(self, candidate, length, radius):
        branch = self.branch(self.position,candidate.xy,self.reference_yaw)
        return -self.priorities[self.mode].index(branch)-min(length,20.)*.01

    def select(self, grid, position, yaw, radius):
        self.position = position
        self.view_radius = radius
        self.register_node(position,grid,radius)
        return super().select(grid,position,yaw,radius)

    def record(self, goal, reached):
        super().record(goal,reached)
        if reached and self.active is not None:
            self.nodes[self.active].visited.add(self.branch(self.position,goal.xy,self.reference_yaw))


def unresolved_opening(grid, radius, tags=()):
    """A conservative size test on connected free/unknown boundaries.

    A gap whose entire bounding box is narrower than the swept diameter
    cannot be an opening on its own. This is a return heuristic, never
    clearance authority or a declaration that the arena is fully mapped.
    """
    # A distant wall sampled through a doorway splits into many short
    # fragments. Do not infer exhaustion while a sizeable fragment remains
    # farther from the launch origin than every confirmed grid box.
    horizon = max((math.hypot(max(abs(x),abs(x+1)),max(abs(y),abs(y+1)))
                   for x,y in tags),default=math.inf)
    for cluster in frontier_clusters(grid):
        if (len(cluster)*grid.resolution >= radius/2
                and math.hypot(*grid.cell_to_world(*cluster[0])) > horizon+radius):
            return True
        xs,ys = zip(*cluster)
        if grid.resolution*math.hypot(max(xs)-min(xs)+1,max(ys)-min(ys)+1) >= 2*radius:
            return True
    return False
