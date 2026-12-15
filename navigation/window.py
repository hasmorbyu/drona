"""Whole-cell planning window around the SLAM origin for rescue maps."""
import math

from navigation.grid import MAX_CELLS


def planning_window(snapshot, yaw):
    width, height = snapshot['width'], snapshot['height']
    if width*height <= MAX_CELLS:
        return snapshot
    if width*height > 2*MAX_CELLS or min(width,height)<2:
        raise ValueError('oversized source grid')
    if min(snapshot['data']) < -1 or max(snapshot['data']) > 100:
        raise ValueError('invalid source grid data')
    h = snapshot['resolution']
    x,y,z = snapshot['origin']['position']
    c,s = math.cos(yaw),math.sin(yaw)
    # Index of map-frame (0,0), in the incoming cell basis.
    u,v = -(c*x+s*y)/h,(s*x-c*y)/h
    if not (0 <= u < width and 0 <= v < height):
        raise ValueError('SLAM origin outside planning window')
    left,bottom,right,top = 0,0,width,height
    while (right-left)*(top-bottom)>MAX_CELLS:
        # Remove the most distant strip. Exterior remains blocked by Grid.
        edge = max(enumerate((u-left,v-bottom,right-u,top-v)),key=lambda item:item[1])[0]
        if edge == 0:
            left += 1
        elif edge == 1:
            bottom += 1
        elif edge == 2:
            right -= 1
        else:
            top -= 1
    origin = dict(snapshot['origin'],position=[x+h*(c*left-s*bottom),y+h*(s*left+c*bottom),z])
    values = []
    for row in range(bottom,top):
        values.extend(snapshot['data'][row*width+left:row*width+right])
    return dict(snapshot, origin=origin, width=right-left, height=top-bottom, data=values,
                source_size=[width,height], window_offset=[left,bottom])
