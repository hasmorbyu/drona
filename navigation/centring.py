"""Look ahead on a checked leg to centre the vehicle in tight passages."""
import math


def centred_aim(grid, start, goal, radius):
    """Return a steering point only when both resulting legs are clear."""
    length = math.dist(start, goal)
    if length < .18:
        return None
    dx = (goal[0]-start[0])/length
    dy = (goal[1]-start[1])/length
    # Begin aligning before the vehicle reaches the narrowest part. The
    # near sample still controls when clearance is already marginal.
    ahead = min(.14, length/2)
    farther = min(.26, length*.75)
    if (grid.clearance(start[0]+dx*farther,start[1]+dy*farther)+.008
            < grid.clearance(start[0]+dx*ahead,start[1]+dy*ahead)):
        ahead = farther
    x, y = start[0]+dx*ahead, start[1]+dy*ahead
    base = grid.clearance(x,y)
    if base > radius+.055:
        return None
    options = []
    for mm in (4,8,12,16,20,24):
        for shift in (mm/1000.,-mm/1000.):
            point = x-dy*shift,y+dx*shift
            clearance = grid.clearance(*point)
            if clearance > base+.002:
                options.append((clearance,-abs(shift),point))
    for _,_,point in sorted(options,reverse=True):
        if (grid.segment_clear(start,point,radius)
                and grid.segment_clear(point,goal,radius)):
            return point
    return None
