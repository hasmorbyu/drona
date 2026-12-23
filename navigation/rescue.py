"""Mission decisions and camera-based grid tagging, independent of vehicle I/O."""
from dataclasses import dataclass
import math

from .planner import plan


@dataclass(frozen=True)
class Detection:
    bearing_rad: float
    confidence: float
    appearance: int = 0
    bounds: tuple = ()


@dataclass(frozen=True)
class Tag:
    grid_box: tuple[int, int]
    xy: tuple[float, float]
    observations: int


class LandmarkTracker:
    """Associate two separated camera bearings before publishing a grid tag."""
    def __init__(self, map_grid_origin, association_m=.40):
        self.origin = map_grid_origin
        self.association_m = association_m
        self.bearings = []
        self.estimates = []

    def observe(self, camera_xy, camera_yaw, detection):
        if len(camera_xy) != 2 or not all(map(math.isfinite, (*camera_xy, camera_yaw,
                                   detection.bearing_rad, detection.confidence))):
            raise ValueError('finite camera observation required')
        if not .65 <= detection.confidence <= 1:
            return
        heading = camera_yaw+detection.bearing_rad
        bx, by = math.cos(heading), math.sin(heading)
        solutions = []
        for prior_xy, ax, ay, appearance in self.bearings:
            if appearance != detection.appearance:
                continue
            distance = math.dist(prior_xy, camera_xy)
            determinant = ax*by-ay*bx
            if not .25 <= distance <= 3 or abs(determinant) < .16:
                continue
            dx, dy = camera_xy[0]-prior_xy[0], camera_xy[1]-prior_xy[1]
            ta = (dx*by-dy*bx)/determinant
            tb = (dx*ay-dy*ax)/determinant
            if .25 <= ta <= 5 and .25 <= tb <= 5:
                solutions.append((distance, (prior_xy[0]+ta*ax, prior_xy[1]+ta*ay)))
        if solutions:
            xy = max(solutions)[1]
            matches = [i for i,(point,count,appearance) in enumerate(self.estimates)
                       if appearance == detection.appearance and math.dist(xy,point) <= self.association_m]
            if len(matches) == 1:
                i = matches[0]
                point, count, appearance = self.estimates[i]
                average = tuple((v*count+w)/(count+1) for v,w in zip(point,xy))
                self.estimates[i] = (average,count+1,appearance)
            elif not matches and len(self.estimates) < 6:
                self.estimates.append((xy,2,detection.appearance))
        self.bearings = (self.bearings+[(tuple(camera_xy),bx,by,detection.appearance)])[-48:]

    def tags(self):
        return [Tag(tuple(math.floor(v-origin) for v,origin in zip(xy,self.origin)),xy,count)
                for xy,count,_ in self.estimates]


def dummy_bearings(image_rgb, focal_x, centre_x):
    """Find the simulated dummy's high-saturation garment in calibrated RGB."""
    import cv2
    import numpy as np

    image = np.asarray(image_rgb)
    if image.ndim != 3 or image.shape[2] != 3 or image.dtype != np.uint8:
        raise ValueError('uint8 RGB image required')
    if not math.isfinite(focal_x) or focal_x <= 0 or not math.isfinite(centre_x):
        raise ValueError('valid camera intrinsics required')
    hue = cv2.cvtColor(image, cv2.COLOR_RGB2HSV)
    detections = []
    for appearance,(lower,upper) in enumerate(((0,8),(12,24),(25,36),(51,83),(95,117),(131,155))):
        mask = cv2.inRange(hue, (lower, 160, 90), (upper, 255, 255))
        count, _, stats, centres = cv2.connectedComponentsWithStats(mask)
        for i in range(1,count):
            left,top,width,height,area = map(int,stats[i])
            if (left<=1 or top<=1 or left+width>=image.shape[1]-1
                    or top+height>=image.shape[0]-1):
                continue
            if width >= 5 and height >= 10 and area >= 70 and height/width >= 1.1:
                focal_offset = centre_x-float(centres[i,0])
                detections.append(Detection(math.atan2(focal_offset,focal_x),
                                            min(1., .65+area/1200),appearance,(left,top,width,height,area)))
    return detections


def launch_axes(rotation):
    """Map a horizontal vector into the grid defined by the launch heading."""
    import numpy as np
    x,y = rotation[:2,0]
    norm = math.hypot(x,y)
    if not math.isfinite(norm) or norm < .9:
        raise ValueError('invalid launch attitude')
    c,s = x/norm,y/norm
    return np.array([[c,s,0.],[-s,c,0.],[0.,0.,1.]])


class GarmentTracker:
    """Calibrated simulator torso geometry, independent of target locations."""
    def __init__(self, origin):
        self.origin = origin
        self.groups = []

    def observe(self, position, rotation, k, detection):
        import numpy as np
        left,top,width,height,area = detection.bounds
        # Reject fragments and implausible silhouettes. The simulated
        # garment is 0.60 m tall on a 0.28 m square torso.
        if (height < 45 or not 1.22 <= height/width <= 2.65
                or area < .65*height*width or detection.confidence < .85):
            return
        u = (left+width/2-k[2])/k[0]
        upper,lower = [rotation @ np.array([u,(v-k[5])/k[4],1.])
                       for v in (top,top+height)]
        a,b = (math.hypot(*r[:2]) for r in (upper,lower))
        if min(a,b) < .1:
            return
        slope = upper[2]/a-lower[2]/b
        if not math.isfinite(slope) or slope <= 0:
            return
        distance = .60/slope+.14
        if not .6 <= distance <= 10:
            return
        direction = upper[:2]/a+lower[:2]/b
        norm = math.hypot(*direction)
        if norm < 1.9:
            return
        xy = tuple(float(p+d*distance/norm) for p,d in zip(position,direction))
        if not all(map(math.isfinite,xy)):
            return
        matches = [points for colour,points in self.groups
                   if colour == detection.appearance and math.dist(points[0][1],xy)<.42]
        if not matches and len(self.groups)<24:
            self.groups.append((detection.appearance,[(position,xy)]))
        elif len(matches)==1 and len(matches[0])<64:
            if all(math.dist(position,p)>=.12 for p,_ in matches[0]):
                matches[0].append((position,xy))

    def tags(self):
        from statistics import median
        result = []
        for _,points in self.groups:
            xy = tuple(median(axis) for axis in zip(*(p for _,p in points)))
            cell = tuple(math.floor(v-o) for v,o in zip(xy,self.origin))
            support = sum(math.dist(xy,p)<.25 and
                          tuple(math.floor(v-o) for v,o in zip(p,self.origin))==cell
                          for _,p in points)
            result.append(Tag(cell,xy,support))
        return result


@dataclass(frozen=True)
class MissionAction:
    state: str
    goal: tuple[float, float] | None = None
    reason: str = ''


class RescueMission:
    """One authority for start, explore, return and landing decisions."""
    def __init__(self, policy, entry, radius, *, deadline_s=1800., reserve_s=45.):
        self.policy, self.entry, self.radius = policy, entry, radius
        self.deadline_s, self.reserve_s = deadline_s, reserve_s
        self.started = None
        self.returning = False
        self.done = False
        self.goal = None

    def start(self, clock_s):
        if self.started is not None or self.done or not math.isfinite(clock_s):
            raise ValueError('mission start requires a fresh mission and valid clock')
        self.started = clock_s

    def abort(self):
        self.done = True
        return MissionAction('LAND', reason='operator abort')

    def record_goal(self, reached):
        if self.goal is not None:
            self.policy.record(self.goal,reached)
            self.goal = None

    def step(self, grid, position, yaw, clock_s, *, healthy, battery, linked, inside_fence):
        if self.done:
            return MissionAction('LAND', reason='mission ended')
        if self.started is None:
            return MissionAction('READY')
        if not healthy or not linked or not inside_fence or not math.isfinite(clock_s) or clock_s < self.started:
            self.done = True
            return MissionAction('LAND', reason='health, link, fence or clock interlock')
        if not math.isfinite(battery) or battery <= .12 or clock_s-self.started >= self.deadline_s:
            self.done = True
            return MissionAction('LAND', reason='critical reserve')
        home = plan(grid,position,self.entry,self.radius)
        if home.status != 'SUCCESS':
            self.done = True
            return MissionAction('LAND', reason='no verified route to entry')
        remaining = self.deadline_s-(clock_s-self.started)
        self.returning |= battery <= .25 or remaining <= self.reserve_s+home.cost_m/.15
        if not self.returning:
            decision = self.policy.select(grid,position,yaw,self.radius)
            if decision.goal is not None:
                self.goal = decision.goal
                return MissionAction('EXPLORE', self.goal.xy, self.goal.reason)
            self.returning = True
        if math.dist(position,self.entry) <= .08:
            self.done = True
            return MissionAction('LAND', reason='returned to entry')
        return MissionAction('RETURN', self.entry, 'verified route to entry')
