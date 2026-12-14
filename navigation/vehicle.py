"""Guarded footprint from static vehicle calibration, never world geometry."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def _pose(element):
    pose=element.find('pose')
    if pose is None:return (0.,)*6
    if pose.get('relative_to') or pose.get('degrees') in ('1','true'):
        raise ValueError('explicit unsupported collision pose convention')
    values=tuple(float(v) for v in (pose.text or '').split())
    if len(values)!=6 or not all(math.isfinite(v) for v in values):raise ValueError('invalid vehicle collision pose')
    if abs(values[3])>1e-6 or abs(values[4])>1e-6:raise ValueError('nonplanar collidable link needs explicit envelope validation')
    return values


def guarded_radius(path: Path) -> float:
    """Level-airframe circle enclosing every supported actual collision box.

    Runtime separately enforces the bounded tilt/altitude envelope. Unsupported
    shapes/conventions fail rather than guessing a smaller guard envelope.
    """
    root=ET.parse(path).getroot();model=root.find('model')
    if model is None:raise ValueError('static vehicle model missing')
    maximum=0.;count=0
    for link in model.findall('link'):
        collisions=link.findall('collision')
        if not collisions:continue
        lx,ly,_,_,_,lyaw=_pose(link);lc,ls=math.cos(lyaw),math.sin(lyaw)
        for collision in collisions:
            cx,cy,_,_,_,yaw=_pose(collision)
            size=collision.findtext('geometry/box/size')
            if size is None:raise ValueError('unsupported collision shape; explicit footprint validation required')
            values=tuple(float(v) for v in size.split())
            if len(values)!=3 or not all(math.isfinite(v) and v>0 for v in values):raise ValueError('invalid collision dimensions')
            c,s=math.cos(yaw),math.sin(yaw)
            for sx in (-values[0]/2,values[0]/2):
                for sy in (-values[1]/2,values[1]/2):
                    x,y=cx+c*sx-s*sy,cy+s*sx+c*sy
                    maximum=max(maximum,math.hypot(lx+lc*x-ls*y,ly+ls*x+lc*y))
            count+=1
    if not count or not .05<=maximum<=.5:raise ValueError('vehicle footprint outside bounded developer profile')
    return maximum
