import math

def side_views(grid, position, axis):
    """Find distant side openings for camera inspection, never for control."""
    x,y=position
    for sign in (-1,1):
        angles=[]
        for i in range(-5,6):
            angle=axis+sign*math.pi/2+math.radians(i*5)
            end=x+2.5*math.cos(angle),y+2.5*math.sin(angle)
            if grid.segment_clear(position,end,.035):
                angles.append(angle)
        if len(angles)>=2:
            yield sign,angles[len(angles)//2]


class JunctionSurvey:
    """Bounded camera looks and short cross-room baselines at visible junctions."""

    def __init__(self):
        self.visited = []
        self.pending = None

    def next_pose(self, grid, position, home, limit, radius):
        distance = math.dist(position, home)
        if self.pending:
            target, bearing = self.pending
            self.pending = None
            if grid.segment_clear(position, target, radius):
                return target, bearing
        if distance < .9 or grid.clearance(*position) <= radius+.045:
            return None
        axis = math.atan2(position[1]-home[1], position[0]-home[0])
        for side, bearing in side_views(grid,position,axis):
            if any(s == side and math.dist(old,position) < 1.6 for s,old in self.visited):
                continue
            for step in (1.2,.96,.72,.60,-1.2,-.96,-.72,-.60):
                target = (position[0]+step*math.cos(axis), position[1]+step*math.sin(axis))
                if (math.dist(target,home) <= limit and grid.clearance(*target)>radius+.045
                        and grid.segment_clear(position,target,radius)):
                    self.visited.append((side,position))
                    self.pending = target,bearing
                    return position,bearing
        return None
