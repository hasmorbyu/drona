"""Pure acceleration-limited waypoint guidance for validated map paths.

The adapter rotates map velocity into continuous odom and applies limit_velocity
again there; a SLAM correction must never rotate a previous odom command in place.
"""
from dataclasses import dataclass
import math
from typing import Sequence
from .safety import Limits, clearance_speed_limit, travel_speed_limit, _finite

Point=tuple[float,float]


def rotate_vector(vector: Point, angle_rad: float) -> Point:
    if len(vector)!=2 or not _finite(*vector,angle_rad):raise ValueError('invalid vector/rotation')
    c,s=math.cos(angle_rad),math.sin(angle_rad)
    return c*vector[0]-s*vector[1],s*vector[0]+c*vector[1]


def limit_velocity(previous: Point, desired: Point, dt: float, limits: Limits = Limits()) -> Point:
    """Bound vector magnitude and vector acceleration, including braking."""
    if len(previous)!=2 or len(desired)!=2 or not _finite(*previous,*desired,dt) or not 0<dt<=limits.max_control_dt_s:
        raise ValueError('invalid control step/vector; stale control must fail closed')
    if math.hypot(*previous)>limits.max_speed_m_s+1e-9:raise ValueError('previous command outside speed envelope')
    speed=math.hypot(*desired)
    if speed>limits.max_speed_m_s:desired=tuple(v*limits.max_speed_m_s/speed for v in desired)
    delta=(desired[0]-previous[0],desired[1]-previous[1]);distance=math.hypot(*delta)
    # Braking and turning both use the stricter configured vector bound.
    step=min(limits.acceleration_m_s2,limits.braking_m_s2)*dt
    if distance<=step:return desired
    return previous[0]+delta[0]*step/distance,previous[1]+delta[1]*step/distance


@dataclass(frozen=True)
class GuidanceCommand:
    velocity_xy: Point
    yaw_rad: float
    yaw_rate_rad_s: float
    path_index: int
    status: str
    distance_to_goal_m: float
    speed_limit_m_s: float


def follow_path(path: Sequence[Point], position: Point, velocity: Point,
                previous_command: Point, dt: float, clearance_m: float, *,
                limits: Limits = Limits(), yaw: float = 0., target_yaw: float | None = None,
                path_index: int = 1, speed_limit_m_s: float | None = None) -> GuidanceCommand:
    """Stop at checked path vertices before turning; no unchecked corner cutting.

    All XY values are in the SAME declared frame. Runtime must check the actual
    current-position-to-active-waypoint swept circle on the latest grid and
    replan/hold if invalid. path_index is returned for persistent progress, so a
    closed path cannot silently jump ahead to a nearby later segment.
    """
    if not path or len(position)!=2 or len(velocity)!=2 or not _finite(*position,*velocity,yaw,dt,clearance_m):raise ValueError('invalid guidance state/path')
    if not isinstance(path_index,int) or isinstance(path_index,bool) or not 0<=path_index<=len(path):raise ValueError('invalid path progress')
    for p in path:
        if len(p)!=2 or not _finite(*p):raise ValueError('invalid path point')
    if target_yaw is not None and not _finite(target_yaw):raise ValueError('invalid yaw target')
    cap=clearance_speed_limit(clearance_m,limits)
    if speed_limit_m_s is not None:
        if not _finite(speed_limit_m_s) or speed_limit_m_s<0:raise ValueError('invalid external speed bound')
        cap=min(cap,speed_limit_m_s)
    index=min(path_index,len(path)-1)
    speed=math.hypot(*velocity)
    # Arrival at intermediate vertices is settled before direction changes.
    while index<len(path)-1 and math.dist(position,path[index])<=limits.goal_tolerance_m and speed<=.01 and math.hypot(*previous_command)<=.01:
        index+=1
    goal_distance=math.dist(position,path[-1]);distance=math.dist(position,path[index])
    at_goal=index==len(path)-1 and goal_distance<=limits.goal_tolerance_m
    desired=(0.,0.)
    if not at_goal and distance>1e-12:
        # PX4's measured response trails the setpoint during braking. Begin
        # tapering farther from the waypoint to leave room for that lag, with
        # the same acceleration and clearance constraints used elsewhere.
        approach=min(distance/1.5, travel_speed_limit(distance-limits.goal_tolerance_m/2,limits))
        if distance <= .50:
            # Near a stopping point reserve .30 s of the .50 s obstacle
            # response window before applying the bounded braking slew.
            approach=min(approach,limits.braking_m_s2*(.50-.30))
        target_speed=min(cap,approach)
        desired=((path[index][0]-position[0])*target_speed/distance,
                 (path[index][1]-position[1])*target_speed/distance)
    command=limit_velocity(previous_command,desired,dt,limits)
    heading_error=0. if target_yaw is None else math.atan2(math.sin(target_yaw-yaw),math.cos(target_yaw-yaw))
    rate=max(-limits.max_yaw_rate_rad_s,min(limits.max_yaw_rate_rad_s,heading_error/max(dt,1e-9)))
    heading=yaw+rate*dt
    settled=at_goal and speed<=.04 and math.hypot(*command)<=.01 and abs(heading_error)<=.03
    status='ARRIVED' if settled else ('BRAKING' if at_goal or cap<=0 else 'TRACKING')
    return GuidanceCommand(command,heading,rate,index,status,goal_distance,cap)


def mission_heading_reference(measured, target, rate_limit):
    """Limit tracking lead to 200 ms. The adapter slews the actual setpoint."""
    if not _finite(measured, target, rate_limit) or rate_limit <= 0:
        raise ValueError('invalid heading reference')
    delta = math.atan2(math.sin(target-measured), math.cos(target-measured))
    lead = .2*rate_limit
    return measured + max(-lead, min(lead, delta))
