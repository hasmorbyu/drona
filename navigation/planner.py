"""Bounded shared A* on live known-free occupancy; no exploration policy.

Eight-connected search rejects corner cutting and validates every swept circular
edge, including exact start/goal connectors. Default Euclidean heuristic is admissible
for distance plus nonnegative clearance-risk cost. Post-search simplification
checks the same full-circle geometry; no optimality claim is made for its output.
"""
from dataclasses import dataclass
import heapq
import math
from numbers import Integral
import time

from .grid import Grid, finite_number, point


@dataclass(frozen=True)
class PlanResult:
    status: str
    path: tuple
    map_revision: str
    cost_m: float
    minimum_clearance_m: float
    expanded: int
    elapsed_s: float
    reason: str


def plan(grid, start, goal, radius, *, max_expansions=100000, timeout_s=.2,
         prioritize_progress=False):
    # Weighted A* for live replanning trades cost optimality for progress.
    # The route still passes all footprint and simplification checks.
    weight = 1.5 if prioritize_progress else 1.
    began = time.monotonic()
    expanded = 0
    revision = grid.revision if isinstance(grid, Grid) else ''

    def result(status, reason, path=(), minimum=0.):
        return PlanResult(status, tuple(path), revision,
                          sum(math.dist(a, b) for a, b in zip(path, path[1:])),
                          minimum, expanded, time.monotonic()-began, reason)

    try:
        if not isinstance(grid, Grid):
            raise ValueError('Grid instance required')
        start, goal = point(start), point(goal)
        if not finite_number(radius) or radius < 0:
            raise ValueError('finite nonnegative radius required')
        if not isinstance(max_expansions, Integral) or isinstance(max_expansions, bool) or max_expansions < 1:
            raise ValueError('positive integer expansion bound required')
        if not finite_number(timeout_s) or not 0 < timeout_s <= 10:
            raise ValueError('planning timeout must be finite in (0,10] seconds')
    except (ValueError, TypeError, OverflowError) as error:
        return result('INVALID_INPUT', str(error))
    deadline = began+timeout_s

    def expired():
        return time.monotonic() >= deadline

    if grid.clearance(*start) <= radius+1e-10:
        return result('INVALID_START', 'start footprint intersects blocked/unknown cell or boundary')
    if expired():
        return result('TIMEOUT', 'planning deadline during start validation')
    if grid.clearance(*goal) <= radius+1e-10:
        return result('INVALID_GOAL', 'goal footprint intersects blocked/unknown cell or boundary')
    if expired():
        return result('TIMEOUT', 'planning deadline during goal validation')
    if grid.segment_clear(start, goal, radius):
        minimum = grid.segment_clearance(start, goal)
        if expired():
            return result('TIMEOUT', 'planning deadline during direct-route validation')
        return result('SUCCESS', 'direct fully checked known-free route',
                      (start,) if start == goal else (start, goal), minimum)
    if expired():
        return result('TIMEOUT', 'planning deadline during direct-route rejection')

    def connectors(xy):
        ix, iy = grid.world_to_cell(*xy)
        out = {}
        for y in range(max(0, iy-1), min(grid.height, iy+2)):
            for x in range(max(0, ix-1), min(grid.width, ix+2)):
                if expired():
                    return None
                if grid.cell_clearance(x, y) > radius+1e-10:
                    centre = grid.cell_to_world(x, y)
                    if grid.segment_clear(xy, centre, radius):
                        out[y*grid.width+x] = math.dist(xy, centre)
        return out

    initial, terminal = connectors(start), connectors(goal)
    if initial is None or terminal is None or expired():
        return result('TIMEOUT', 'planning deadline during endpoint connectors')
    if not initial or not terminal:
        return result('NO_PATH', 'valid endpoint has no safe connection to eight-connected grid')
    terminal_id = grid.width*grid.height
    costs, parents, queue = {}, {}, []
    serial = 0
    for node, cost in initial.items():
        centre = grid.cell_to_world(node % grid.width, node//grid.width)
        costs[node], parents[node] = cost, None
        heapq.heappush(queue, (cost+weight*math.dist(centre, goal), cost, serial, node))
        serial += 1
    neighbours = ((-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1))
    found = False
    while queue:
        if expired():
            return result('TIMEOUT', 'planning deadline reached')
        _, cost, _, node = heapq.heappop(queue)
        if cost != costs.get(node):
            continue
        if node == terminal_id:
            found = True
            break
        if expanded >= max_expansions:
            return result('TIMEOUT', 'bounded expansion limit reached')
        expanded += 1
        ix, iy = node % grid.width, node//grid.width
        if node in terminal:
            total = cost+terminal[node]
            if total < costs.get(terminal_id, math.inf):
                costs[terminal_id], parents[terminal_id] = total, node
                heapq.heappush(queue, (total, total, serial, terminal_id))
                serial += 1
        for dx, dy in neighbours:
            if expired():
                return result('TIMEOUT', 'planning deadline during edge checks')
            jx, jy = ix+dx, iy+dy
            if not (0 <= jx < grid.width and 0 <= jy < grid.height):
                continue
            clearance = grid.cell_clearance(jx, jy)
            if clearance <= radius+1e-10:
                continue
            if dx and dy and (grid.cell_clearance(ix+dx, iy) <= radius+1e-10 or
                              grid.cell_clearance(ix, iy+dy) <= radius+1e-10):
                continue
            # Fixed nonnegative risk penalty biases routes away from obstacles.
            # cost_m in the public result remains physical simplified path length.
            distance = grid.resolution*math.hypot(dx, dy)
            risk = .02/max(clearance-radius, .05)
            total = cost+distance*(1+min(1., risk))
            other = jy*grid.width+jx
            if total < costs.get(other, math.inf) and grid.edge_clear(ix, iy, jx, jy, radius):
                costs[other], parents[other] = total, node
                centre = grid.cell_to_world(jx, jy)
                heapq.heappush(queue, (total+weight*math.dist(centre, goal), total, serial, other))
                serial += 1
    if not found:
        return result('NO_PATH', 'known-free inflated map has no connected route')

    chain, node = [goal], parents[terminal_id]
    while node is not None:
        chain.append(grid.cell_to_world(node % grid.width, node//grid.width))
        node = parents[node]
    chain.append(start)
    chain.reverse()
    chain = [p for i, p in enumerate(chain) if i == 0 or p != chain[i-1]]
    # Greedy visibility simplification is purely geometric, not a trajectory fit.
    simplified, index = [chain[0]], 0
    while index < len(chain)-1:
        # Bisect the interval to find a visible waypoint. A
        # non-monotone visibility boundary may leave extra turns, but no
        # shortcut is used without checking its entire swept footprint.
        good, bad = index, len(chain)
        while good+1 < bad:
            if expired():
                return result('TIMEOUT', 'planning deadline during geometric simplification')
            following = (good+bad)//2
            if grid.segment_clear(chain[index],chain[following],radius):
                good = following
            else:
                bad = following
        if good == index:
            return result('NO_PATH', 'internal route failed final swept-circle validation')
        simplified.append(chain[good])
        index = good
    minimum = math.inf
    for a, b in zip(simplified, simplified[1:]):
        minimum = min(minimum, grid.segment_clearance(a, b))
        if expired():
            return result('TIMEOUT', 'planning deadline during final clearance verification')
    return result('SUCCESS', 'A* route with fully checked geometric simplification', simplified, minimum)
