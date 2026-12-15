"""Conservative per-goal obstacle layer for the centred planar scanner."""
import math

from navigation.grid import Grid


def scan_hits(state):
    """Use only local measured returns. Never infer free space from a miss."""
    scan = state['scan']
    if (not state['ready'] or abs(state['scan_stamp_sim_s']-state['odom_stamp_sim_s']) > .2
            or math.hypot(*scan['mount_xy']) > .001 or abs(scan['mount_yaw']) > .001):
        raise ValueError('unaligned obstacle observation')
    x, y, yaw = state['map_pose']
    hits = []
    for i, r in enumerate(scan['ranges']):
        if r is None or r >= scan['range_max'] or r > 2.0:
            continue
        if not math.isfinite(r) or r < scan['range_min']:
            raise ValueError('invalid obstacle return')
        angle = yaw + scan['angle_min'] + i*scan['angle_increment']
        hits.append((x+r*math.cos(angle), y+r*math.sin(angle)))
    return hits


def add_obstacles(base, hits):
    grid = Grid.from_snapshot(base)
    data = list(grid.data)
    for point in hits:
        x, y = grid.world_to_cell(*point)
        if 0 <= x < grid.width and 0 <= y < grid.height:
            data[y*grid.width+x] = 100
    snapshot = dict(base, data=data, parent_revision=grid.revision,
                    layer='local_lidar_hits', hits_map_xy=hits)
    updated = Grid.from_snapshot(snapshot)
    snapshot['revision'] = updated.revision
    return updated, snapshot


def blocking_hits(state, target, radius):
    """Recheck the stopped vehicle's intended sweep on a fresh scan."""
    x, y = state['map_pose'][:2]
    dx, dy = target[0]-x, target[1]-y
    length_sq = dx*dx + dy*dy
    result = []
    for a, b in scan_hits(state):
        t = ((a-x)*dx + (b-y)*dy)/length_sq if length_sq else 0.
        t = min(1., max(0., t))
        if math.hypot(a-x-t*dx, b-y-t*dy) <= radius:
            result.append((a, b))
    return result
