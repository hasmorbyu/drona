"""Pure Phase3 safety gates; no simulator, ROS or vehicle I/O.

Distances include the circumscribed guarded footprint and explicit margin. These
provisional simulation limits are not a physical-aircraft safety certification.
"""
from dataclasses import dataclass
import math
from typing import Mapping, Sequence

Point = tuple[float, float]


def _finite(*values):
    return all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in values)


@dataclass(frozen=True)
class Limits:
    max_speed_m_s: float = .3
    acceleration_m_s2: float = .3
    braking_m_s2: float = .3
    max_yaw_rate_rad_s: float = .3
    footprint_radius_m: float = .21257972537598532
    margin_m: float = .15
    uncertainty_m: float = .05
    reaction_s: float = .2
    altitude_tolerance_m: float = .2
    max_position_variance_m2: float = .25
    actual_speed_limit_m_s: float = .35
    flow_quality_min: int = 100
    innovation_ratio_max: float = 1.
    max_source_age_sim_s: float = .2
    max_source_age_wall_s: float = 1.
    max_map_age_sim_s: float = 2.5
    max_map_age_wall_s: float = 3.
    max_control_dt_s: float = .2
    goal_tolerance_m: float = .06

    def __post_init__(self):
        numbers=tuple(getattr(self,k) for k in self.__dataclass_fields__)
        if not _finite(*numbers):raise ValueError('finite numeric limits required')
        if not 0 < self.max_speed_m_s <= .3 or not 0 < self.acceleration_m_s2 <= .3 or not 0 < self.braking_m_s2 <= .3:
            raise ValueError('Phase3 speed/acceleration/braking limits exceed authorised envelope')
        if not 0 < self.max_yaw_rate_rad_s <= .3 or self.footprint_radius_m <= 0 or self.margin_m < .15:
            raise ValueError('invalid yaw/footprint/margin limit')
        if self.uncertainty_m < 0 or self.reaction_s < .2:
            raise ValueError('uncertainty must be nonnegative and reaction at least0.2s')
        if any(getattr(self,k)<=0 for k in ['altitude_tolerance_m','max_position_variance_m2','actual_speed_limit_m_s','innovation_ratio_max','max_source_age_sim_s','max_source_age_wall_s','max_map_age_sim_s','max_map_age_wall_s','max_control_dt_s','goal_tolerance_m']):
            raise ValueError('positive safety bounds required')
        if not 0 <= self.flow_quality_min <= 255:raise ValueError('invalid flow threshold')

    @property
    def reserved_radius_m(self):
        return self.footprint_radius_m+self.margin_m+self.uncertainty_m


@dataclass(frozen=True)
class SampleStamp:
    sim_s: float
    wall_s: float


@dataclass(frozen=True)
class SafetyState:
    now_sim_s: float
    now_wall_s: float
    samples: Mapping[str, SampleStamp]
    velocity_xy: Point
    altitude_m: float
    target_altitude_m: float
    variance_xy: Point
    authority_until_wall_s: float
    clearance_m: float
    scan_distance_m: float
    flow_quality: int
    range_m: float
    innovation_ratio: float
    flags_ok: bool
    mapping_ready: bool
    tf_valid: bool
    range_min_m: float = .02
    range_max_m: float = 4.
    reset_latched: bool = False
    clock_reset: bool = False
    airborne: bool = True
    route_scan_blocked: bool = False


@dataclass(frozen=True)
class SafetyDecision:
    action: str
    reason: str
    speed_limit_m_s: float = 0.
    stopping_distance_m: float = 0.


def stopping_distance(speed_m_s: float, limits: Limits = Limits()) -> float:
    """Reaction plus constant-deceleration stopping travel, excluding footprint."""
    if not _finite(speed_m_s) or speed_m_s<0:raise ValueError('finite nonnegative speed required')
    return speed_m_s*limits.reaction_s+speed_m_s**2/(2*limits.braking_m_s2)


def travel_speed_limit(travel_m: float, limits: Limits = Limits()) -> float:
    if not _finite(travel_m):raise ValueError('finite stopping travel required')
    if travel_m<=0:return 0.
    a,t=limits.braking_m_s2,limits.reaction_s
    return min(limits.max_speed_m_s,math.sqrt((a*t)**2+2*a*travel_m)-a*t)


def clearance_speed_limit(clearance_m: float, limits: Limits = Limits()) -> float:
    """Maximum speed whose stop fits nearest map clearance including all reserves."""
    if not _finite(clearance_m):raise ValueError('finite clearance required')
    return travel_speed_limit(clearance_m-limits.reserved_radius_m,limits)


def assess(state: SafetyState, limits: Limits = Limits()) -> SafetyDecision:
    """Fail closed. Missing/bad source while airborne requests LAND, never truth.

    Required stamps: odom,scan,tf,map,flow,range,innovation. These denote source
    simulation timestamps and monotonic reception time, not guessed wall stamps.
    Active aiding flags alone do not establish optical measurement fusion age.
    """
    def fault(reason):return SafetyDecision('HOLD' if getattr(state,'airborne',True) is False else 'LAND',reason)
    try:
        scalars=[state.now_sim_s,state.now_wall_s,*state.velocity_xy,state.altitude_m,state.target_altitude_m,
            *state.variance_xy,state.authority_until_wall_s,state.clearance_m,state.scan_distance_m,
            state.range_m,state.range_min_m,state.range_max_m,state.innovation_ratio,state.flow_quality]
        if len(state.velocity_xy)!=2 or len(state.variance_xy)!=2 or not _finite(*scalars):return fault('NONFINITE_OR_INVALID_STATE')
        for key in ['flags_ok','mapping_ready','tf_valid','reset_latched','clock_reset','airborne','route_scan_blocked']:
            if not isinstance(getattr(state,key),bool):return fault('INVALID_HEALTH_FLAGS')
        if state.now_sim_s<=0 or state.now_wall_s<=0:return fault('INVALID_CLOCK')
        if state.clock_reset or state.reset_latched:return fault('CLOCK_OR_ESTIMATOR_RESET')
        if not state.flags_ok:return fault('ESTIMATOR_AIDING_OR_INNOVATION_FLAGS')
        if not state.tf_valid:return fault('INVALID_TF')
        if not state.mapping_ready:return fault('MAPPING_NOT_READY')
        if state.now_wall_s >= state.authority_until_wall_s:return fault('AUTHORITY_EXPIRED')
        for name in ('odom','scan','tf','map','flow','range','innovation'):
            sample=state.samples.get(name)
            if sample is None or not _finite(sample.sim_s,sample.wall_s):return fault('MISSING_OR_INVALID_'+name.upper())
            sim_age=state.now_sim_s-sample.sim_s;wall_age=state.now_wall_s-sample.wall_s
            sim_limit=limits.max_map_age_sim_s if name=='map' else limits.max_source_age_sim_s
            wall_limit=limits.max_map_age_wall_s if name=='map' else limits.max_source_age_wall_s
            future_limit=.25 if name=='tf' else .05
            if sim_age < -future_limit or wall_age < -.01:return fault('FUTURE_'+name.upper())
            if sim_age>sim_limit or wall_age>wall_limit:return fault('STALE_'+name.upper())
        if not isinstance(state.flow_quality,int) or isinstance(state.flow_quality,bool) or not 0 <= state.flow_quality <= 255 or state.flow_quality < limits.flow_quality_min:return fault('OPTICAL_FLOW_UNUSABLE')
        if state.range_min_m<=0 or state.range_max_m<=state.range_min_m or not state.range_min_m<=state.range_m<=state.range_max_m:return fault('RANGE_OUTSIDE_SENSOR_LIMITS')
        if state.innovation_ratio<0 or state.innovation_ratio>limits.innovation_ratio_max:return fault('INNOVATION_RATIO')
        if min(state.variance_xy)<0 or max(state.variance_xy)>limits.max_position_variance_m2:return fault('POSITION_UNCERTAINTY')
        if abs(state.altitude_m-state.target_altitude_m)>limits.altitude_tolerance_m:return fault('ALTITUDE_ENVELOPE')
        speed=math.hypot(*state.velocity_xy)
        stop=stopping_distance(speed,limits)
        if speed>limits.actual_speed_limit_m_s:return fault('ACTUAL_SPEED_ENVELOPE')
        available=min(state.clearance_m-limits.reserved_radius_m,state.scan_distance_m)
        if available<0:return SafetyDecision('HOLD','FOOTPRINT_OR_MARGIN_CLEARANCE',0.,stop)
        if stop>available+1e-6:return SafetyDecision('HOLD','STOPPING_CLEARANCE',0.,stop)
        if state.route_scan_blocked:return SafetyDecision('HOLD','LIVE_SCAN_BLOCKS_SEGMENT',0.,stop)
        cap=travel_speed_limit(available,limits)
        if cap<=1e-6:return SafetyDecision('HOLD','NO_STOPPING_TRAVEL',0.,stop)
        return SafetyDecision('GO','HEALTHY',cap,stop)
    except (AttributeError,TypeError,ValueError,OverflowError):
        return fault('MALFORMED_STATE')


def scan_clearance(ranges: Sequence[float], angle_min: float, angle_increment: float,
                   velocity_body: Point, range_min: float, range_max: float,
                   halfwidth: float) -> float:
    """Travel until a body-frame swept circle touches a measured scan point.

    Caller includes footprint/margin/uncertainty in halfwidth. LiDAR XY mount
    offset must be compensated upstream. Full-circle scan required. Missing,
    NaN or negative-infinite rays conservatively return zero. Positive infinity
    denotes no return within sensor range, so only range_max travel is credited.
    This does not detect off-plane obstacles or replace the known-free grid gate.
    """
    try:
        if not _finite(angle_min,angle_increment,*velocity_body,range_min,range_max,halfwidth):return 0.
        if len(velocity_body)!=2 or not ranges or angle_increment==0 or halfwidth<=0 or not 0<range_min<range_max:return 0.
        coverage=abs(angle_increment)*len(ranges)
        if abs(angle_increment)>.05 or not 2*math.pi-.1<=coverage<=2*math.pi+.1:return 0.
        speed=math.hypot(*velocity_body)
        unit=(velocity_body[0]/speed,velocity_body[1]/speed) if speed>1e-9 else None
        result=max(0.,range_max-halfwidth)
        for i,value in enumerate(ranges):
            if not isinstance(value,(int,float)) or math.isnan(value) or value==-math.inf or value<range_min:return 0.
            distance=min(value,range_max)
            if distance<halfwidth:return 0.
            if unit is None:
                result=min(result,distance-halfwidth);continue
            angle=angle_min+i*angle_increment
            px,py=distance*math.cos(angle),distance*math.sin(angle)
            along=px*unit[0]+py*unit[1];side=abs(px*unit[1]-py*unit[0])
            if along>0 and side<=halfwidth:
                result=min(result,max(0.,along-math.sqrt(max(0.,halfwidth**2-side**2))))
        return result
    except (TypeError,ValueError,OverflowError):return 0.
