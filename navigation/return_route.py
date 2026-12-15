"""Choose an observed stopping point for long live returns."""
import math


def return_stops(grid, visits, start, home, radius):
    distance = math.dist(start,home)
    if distance <= 4.5:
        return (home,)
    choices = []
    for point in visits:
        a,b = math.dist(start,point),math.dist(point,home)
        if min(a,b) < 1. or max(a,b) >= distance-.75:
            continue
        clearance = grid.clearance(*point)
        if clearance >= radius+.07:
            choices.append((max(a,b)-min(.2,clearance-radius),point))
    # This is a request for the shared live planner, never path authority.
    return (min(choices)[1],home) if choices else (home,)
