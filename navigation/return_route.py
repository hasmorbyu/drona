"""Choose an observed stopping point for long live returns."""
import math


def return_stops(grid, visits, start, home, radius):
    distance = math.dist(start,home)
    if distance <= 4.5:
        return (home,)
    choices = []
    def consider(point):
        a,b = math.dist(start,point),math.dist(point,home)
        if min(a,b) < 1. or max(a,b) >= distance-.75:
            return
        clearance = grid.clearance(*point)
        if clearance >= radius+.07:
            choices.append((max(a,b)-min(.2,clearance-radius),point))
    for point in visits:
        consider(point)
    # A long crossing can leave only near-home visits suitable for a stop.
    # Look between consecutive visits for a roomier, more balanced stop.
    if visits and (not choices or min(choices)[0] > .65*distance):
        trail = [home, *visits, start]
        for a,b in zip(trail,trail[1:]):
            for i in range(1,8):
                point = tuple(x+(y-x)*i/8 for x,y in zip(a,b))
                if grid.segment_clear(a,point,radius) and grid.segment_clear(point,b,radius):
                    consider(point)
    # This is a request for the shared live planner, never path authority.
    return (min(choices)[1],home) if choices else (home,)
