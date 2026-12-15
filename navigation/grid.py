"""Immutable 2D occupancy snapshot and conservative swept-circle geometry.

Only live sensor-derived occupancy belongs here. No simulator/world interface.
An unknown cell, or occupancy >= 50, is a closed obstacle square. Map exterior
is also blocked. Tangency to an obstacle or the map boundary is rejected.
Uses only the Python standard library in both ROS and isolated PX4 processes.
"""
from bisect import bisect_left, bisect_right
from dataclasses import dataclass, field
from functools import lru_cache
from navigation.map_rows import encode_cells
import hashlib
import json
import math
from numbers import Integral, Real


MAX_CELLS = 250_000
OCCUPIED_THRESHOLD = 50
Point = tuple[float, float]


@lru_cache(maxsize=1024)
def _blocked(row):
    if min(row) < -1 or max(row) > 100:
        raise ValueError('occupancy values must be integer -1 or 0..100')
    return tuple(x for x,v in enumerate(row) if v < 0 or v >= OCCUPIED_THRESHOLD)


def finite_number(value):
    try:
        return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)
    except (OverflowError, TypeError, ValueError):
        return False


def point(value):
    """Validate an XY pair without coercing strings/bools into coordinates."""
    if (not isinstance(value, (tuple, list)) or len(value) != 2
            or not all(finite_number(v) and abs(v) <= 1e9 for v in value)):
        raise ValueError('point must contain two finite numeric coordinates within +/-1e9m')
    return float(value[0]), float(value[1])


def _point_rect_sq(x, y, x0, y0, x1, y1):
    dx = max(x0-x, 0., x-x1)
    dy = max(y0-y, 0., y-y1)
    return dx*dx+dy*dy


def _point_segment_sq(x, y, ax, ay, bx, by):
    dx, dy = bx-ax, by-ay
    length_sq = dx*dx+dy*dy
    t = min(1., max(0., ((x-ax)*dx+(y-ay)*dy)/length_sq)) if length_sq else 0.
    return (x-ax-t*dx)**2+(y-ay-t*dy)**2


def _segment_rect_sq(ax, ay, bx, by, x0, y0, x1, y1):
    """Exact segment-to-closed-AABB distance squared (no point sampling)."""
    lo, hi = 0., 1.
    for origin, delta, low, high in ((ax, bx-ax, x0, x1), (ay, by-ay, y0, y1)):
        if delta == 0:
            if origin < low or origin > high:
                break
        else:
            t0, t1 = (low-origin)/delta, (high-origin)/delta
            if t0 > t1:
                t0, t1 = t1, t0
            lo, hi = max(lo, t0), min(hi, t1)
            if lo > hi:
                break
    else:
        return 0.
    return min(_point_rect_sq(ax, ay, x0, y0, x1, y1),
               _point_rect_sq(bx, by, x0, y0, x1, y1),
               *(_point_segment_sq(x, y, ax, ay, bx, by)
                 for x, y in ((x0, y0), (x1, y0), (x0, y1), (x1, y1))))


@dataclass(frozen=True, kw_only=True)
class Grid:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    data: tuple[int, ...]
    revision: str
    _rows: tuple = field(init=False, repr=False, compare=False)
    _row_ids: tuple = field(init=False, repr=False, compare=False)
    _cos: float = field(init=False, repr=False, compare=False)
    _sin: float = field(init=False, repr=False, compare=False)
    _cell_clearances: dict = field(default_factory=dict, init=False, repr=False, compare=False)
    _edges: dict = field(default_factory=dict, init=False, repr=False, compare=False)

    def __post_init__(self):
        if any(not isinstance(n, Integral) or isinstance(n, bool) or n <= 0 for n in (self.width, self.height)):
            raise ValueError('positive integer grid dimensions required')
        if self.width*self.height > MAX_CELLS:
            raise ValueError('grid exceeds bounded 250000-cell resource limit')
        if not finite_number(self.resolution) or not .001 <= self.resolution <= 10:
            raise ValueError('resolution must be finite within [0.001,10] metres')
        if (not all(finite_number(v) for v in (self.origin_x, self.origin_y, self.origin_yaw))
                or abs(self.origin_x) > 1e9 or abs(self.origin_y) > 1e9):
            raise ValueError('finite planar map origin within +/-1e9m required')
        if not isinstance(self.revision, str) or not self.revision or len(self.revision) > 256:
            raise ValueError('bounded nonempty map revision required')
        # The bounded length test avoids copying an oversized declared map.
        if not hasattr(self.data, '__len__') or len(self.data) != self.width*self.height:
            raise ValueError('occupancy data length differs from grid dimensions')
        values = tuple(self.data)
        # JSON and ROS deliver native ints. Avoid ABC dispatch per cell
        # while preserving Integral support and rejecting booleans.
        if set(map(type, values)) != {int}:
            if any(not isinstance(v, Integral) or isinstance(v, bool) for v in values):
                raise ValueError('occupancy values must be integer -1 or 0..100')
            values = tuple(map(int, values))
        rows = tuple(_blocked(values[i:i+self.width])
                     for i in range(0,len(values),self.width))
        object.__setattr__(self, 'data', values)
        object.__setattr__(self, '_rows', rows)
        object.__setattr__(self, '_row_ids', tuple(y for y, row in enumerate(rows) if row))
        object.__setattr__(self, '_cos', math.cos(self.origin_yaw))
        object.__setattr__(self, '_sin', math.sin(self.origin_yaw))

    @staticmethod
    def snapshot_geometry(snapshot):
        """Read mapping/monitor.py's live OccupancyGrid JSON schema.

        Revision hashes geometry/data, not publication time: identical republished
        maps retain their revision. Nonplanar or malformed origins are rejected.
        """
        if not isinstance(snapshot, dict) or snapshot.get('frame_id') != 'map':
            raise ValueError('expected a map-frame occupancy snapshot')
        try:
            origin = snapshot['origin']
            xyz = origin['position']
            q = origin['quaternion_xyzw']
            if len(xyz) != 3 or len(q) != 4 or not all(finite_number(v) for v in [*xyz, *q]):
                raise ValueError('invalid finite map origin/quaternion')
            if abs(sum(v*v for v in q)-1.) > 1e-5 or abs(q[0]) > 1e-6 or abs(q[1]) > 1e-6 or abs(xyz[2]) > 1e-6:
                raise ValueError('map origin must be a normalised planar transform')
            yaw = math.atan2(2*q[3]*q[2], 1-2*q[2]**2)
            geometry = dict(width=snapshot['width'], height=snapshot['height'],
                            resolution=snapshot['resolution'], origin_x=xyz[0],
                            origin_y=xyz[1], origin_yaw=yaw, data=snapshot['data'])
            # Preserve the original sorted JSON hash, including float formatting.
            metadata = dict(geometry)
            values = metadata.pop('data')
            if not isinstance(values, (tuple, list)):
                raise ValueError('expected occupancy array')
            cells = encode_cells(values).replace(b',\n', b',')
            suffix = json.dumps(metadata, sort_keys=True, separators=(',', ':'),
                                allow_nan=False).encode()[1:]
            revision = hashlib.sha256(b'{"data":[' + cells + b'],' + suffix).hexdigest()
            return geometry, revision
        except (KeyError, TypeError, OverflowError) as error:
            raise ValueError('invalid occupancy snapshot: '+str(error)) from error

    @classmethod
    def from_snapshot(cls, snapshot):
        geometry, revision = cls.snapshot_geometry(snapshot)
        return cls(**geometry, revision=revision)

    def _local(self, xy):
        x, y = point(xy)
        dx, dy = x-self.origin_x, y-self.origin_y
        return self._cos*dx+self._sin*dy, -self._sin*dx+self._cos*dy

    def world_to_cell(self, x, y):
        """Return integer indices, including out-of-bounds indices for exterior."""
        lx, ly = self._local((x, y))
        return math.floor(lx/self.resolution), math.floor(ly/self.resolution)

    def cell_to_world(self, ix, iy):
        if any(not isinstance(n, Integral) or isinstance(n, bool) for n in (ix, iy)) or not (0 <= ix < self.width and 0 <= iy < self.height):
            raise ValueError('cell outside map')
        x, y = (ix+.5)*self.resolution, (iy+.5)*self.resolution
        return self.origin_x+self._cos*x-self._sin*y, self.origin_y+self._sin*x+self._cos*y

    def clearance(self, x, y):
        """Exact nearest closed obstacle square/boundary distance in metres."""
        x, y = self._local((x, y))
        best = min(x, y, self.width*self.resolution-x, self.height*self.resolution-y)
        if best <= 0:
            return 0.
        best_sq = best*best
        # Visit only nonempty rows in increasing vertical-distance order.
        split = bisect_left(self._row_ids, y/self.resolution)
        left, right = split-1, split
        while left >= 0 or right < len(self._row_ids):
            candidates = []
            if left >= 0:
                row = self._row_ids[left]
                candidates.append((max(row*self.resolution-y, 0., y-(row+1)*self.resolution), -1, row))
            if right < len(self._row_ids):
                row = self._row_ids[right]
                candidates.append((max(row*self.resolution-y, 0., y-(row+1)*self.resolution), 1, row))
            dy, direction, row = min(candidates)
            if dy*dy >= best_sq:
                break
            if direction < 0:
                left -= 1
            else:
                right += 1
            xs = self._rows[row]
            index = bisect_left(xs, x/self.resolution)
            for cell in xs[max(0, index-1):index+1]:
                best_sq = min(best_sq, _point_rect_sq(x, y, cell*self.resolution,
                    row*self.resolution, (cell+1)*self.resolution, (row+1)*self.resolution))
            if best_sq == 0:
                return 0.
        return math.sqrt(best_sq)

    def cell_clearance(self, ix, iy):
        key = ix, iy
        if key not in self._cell_clearances:
            self._cell_clearances[key] = self.clearance(*self.cell_to_world(ix, iy))
        return self._cell_clearances[key]

    def segment_clearance(self, a, b, *, cutoff=None):
        """Exact swept-centreline minimum clearance, optionally early-return.

        With cutoff, a returned value <=cutoff proves rejection and need not be
        the global minimum. A value >cutoff remains the exact global minimum.
        """
        ax, ay = self._local(a)
        bx, by = self._local(b)
        best = min(ax, ay, bx, by, self.width*self.resolution-ax,
                   self.width*self.resolution-bx, self.height*self.resolution-ay,
                   self.height*self.resolution-by)
        if best <= 0:
            return 0.
        if cutoff is not None and best <= cutoff:
            return best
        # The nearest obstacle to either endpoint bounds the swept minimum.
        best = min(best,self.clearance(*a),self.clearance(*b))
        # AABB expanded by current best: cells outside cannot reduce it.
        xlo = max(0, math.ceil((min(ax, bx)-best)/self.resolution)-1)
        xhi = min(self.width-1, math.floor((max(ax, bx)+best)/self.resolution))
        ylo = max(0, math.ceil((min(ay, by)-best)/self.resolution)-1)
        yhi = min(self.height-1, math.floor((max(ay, by)+best)/self.resolution))
        best_sq = best*best
        for row in self._row_ids[bisect_left(self._row_ids, ylo):bisect_right(self._row_ids, yhi)]:
            xs = self._rows[row]
            for col in xs[bisect_left(xs, xlo):bisect_right(xs, xhi)]:
                # Distance between the bounding boxes is a lower bound.
                # Skip exact intersection work only if it cannot improve best.
                left, bottom = col*self.resolution, row*self.resolution
                dx = max(left-max(ax,bx), min(ax,bx)-(col+1)*self.resolution, 0.)
                dy = max(bottom-max(ay,by), min(ay,by)-(row+1)*self.resolution, 0.)
                if dx*dx+dy*dy >= best_sq:
                    continue
                distance = _segment_rect_sq(ax, ay, bx, by, col*self.resolution,
                    row*self.resolution, (col+1)*self.resolution, (row+1)*self.resolution)
                best_sq = min(best_sq, distance)
                if cutoff is not None and best_sq <= cutoff*cutoff:
                    return math.sqrt(best_sq)
                if best_sq == 0:
                    return 0.
        return math.sqrt(best_sq)

    def segment_clear(self, a, b, radius):
        if not finite_number(radius) or radius < 0:
            raise ValueError('nonnegative finite swept-circle radius required')
        # Boolean collision needs only cells in the requested swept AABB, not
        # the nearest obstacle anywhere in the map. This is still exact geometry.
        ax, ay = self._local(a)
        bx, by = self._local(b)
        required = radius+1e-10  # increases rejection, never relaxes clearance
        if min(ax, ay, bx, by, self.width*self.resolution-ax,
               self.width*self.resolution-bx, self.height*self.resolution-ay,
               self.height*self.resolution-by) <= required:
            return False
        xlo = max(0, math.ceil((min(ax, bx)-required)/self.resolution)-1)
        xhi = min(self.width-1, math.floor((max(ax, bx)+required)/self.resolution))
        ylo = max(0, math.ceil((min(ay, by)-required)/self.resolution)-1)
        yhi = min(self.height-1, math.floor((max(ay, by)+required)/self.resolution))
        for row in self._row_ids[bisect_left(self._row_ids, ylo):bisect_right(self._row_ids, yhi)]:
            xs = self._rows[row]
            for col in xs[bisect_left(xs, xlo):bisect_right(xs, xhi)]:
                if _segment_rect_sq(ax, ay, bx, by, col*self.resolution,
                    row*self.resolution, (col+1)*self.resolution,
                    (row+1)*self.resolution) <= required*required:
                    return False
        return True

    def edge_clear(self, ix, iy, jx, jy, radius):
        key = tuple(sorted(((ix, iy), (jx, jy))))+(float(radius),)
        if key not in self._edges:
            # Distance-to-obstacle is 1-Lipschitz. Every centreline point is at
            # most half an edge length from one endpoint, giving a safe shortcut.
            lower = min(self.cell_clearance(ix, iy), self.cell_clearance(jx, jy))
            if lower > radius+.5*self.resolution*math.hypot(jx-ix, jy-iy)+1e-10:
                valid = True
            else:
                valid = self.segment_clear(self.cell_to_world(ix, iy),
                                           self.cell_to_world(jx, jy), radius)
            if len(self._edges) >= 100000:
                self._edges.clear()
            self._edges[key] = valid
        return self._edges[key]
