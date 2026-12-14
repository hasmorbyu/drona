"""First-publication estimator convergence; no ROS, simulator or pose inputs.

This gate only delays the first output. The adapter permanently latches any
estimator reset after publication; opening this gate never clears that fault.
"""
import math


class InitialReadiness:
    MINIMUM_CLOCK_NS=5_000_000_000
    CONTINUOUS_HEALTH_NS=2_000_000_000
    MAXIMUM_SAMPLE_GAP_NS=200_000_000
    MAXIMUM_WALL_GAP_S=1.

    def __init__(self, *, navigation=False):
        if navigation:
            self.MINIMUM_CLOCK_NS=12_000_000_000
            self.CONTINUOUS_HEALTH_NS=4_000_000_000
        self.invalidate('waiting for validated estimator samples')

    def invalidate(self,reason):
        self.counter=None
        self.start_ns=None
        self.last_stamp_ns=None
        self.last_wall_s=None
        self.reason=str(reason)

    def continuity_error(self,clock_ns,wall_s):
        if self.last_stamp_ns is None:return None
        if clock_ns-self.last_stamp_ns>self.MAXIMUM_SAMPLE_GAP_NS:
            return 'initial estimator sample missing/stale in simulation time'
        if not math.isfinite(wall_s) or wall_s<self.last_wall_s or wall_s-self.last_wall_s>self.MAXIMUM_WALL_GAP_S:
            return 'initial estimator sample missing/stale in wall time'
        return None

    def observe(self,clock_ns,stamp_ns,counter,wall_s):
        """Consume one already validated state; return whether first output may start."""
        if (not isinstance(clock_ns,int) or clock_ns<=0
                or not isinstance(stamp_ns,int) or stamp_ns<=0
                or not isinstance(counter,int) or not 0<=counter<=255
                or not math.isfinite(wall_s)):
            self.invalidate('invalid estimator initialization sample metadata')
            raise ValueError(self.reason)
        if self.last_stamp_ns is not None and stamp_ns<=self.last_stamp_ns:
            self.invalidate('initial odometry measurement timestamp stalled/reset')
            raise ValueError(self.reason)
        gap=self.continuity_error(clock_ns,wall_s)
        if gap:self.invalidate(gap)
        if self.counter is not None and counter!=self.counter:
            self.invalidate('estimator reset counter changed during initialization')
        if self.start_ns is None:
            self.start_ns=stamp_ns;self.counter=counter
        self.last_stamp_ns=stamp_ns;self.last_wall_s=wall_s
        stable_ns=stamp_ns-self.start_ns
        opened=clock_ns>=self.MINIMUM_CLOCK_NS and stable_ns>=self.CONTINUOUS_HEALTH_NS
        self.reason=('initial estimator convergence complete' if opened else
            f'waiting for estimator convergence: clock {clock_ns*1e-9:.2f}/{self.MINIMUM_CLOCK_NS*1e-9:.2f}s, '
            f'healthy source {stable_ns*1e-9:.2f}/{self.CONTINUOUS_HEALTH_NS*1e-9:.2f}s, reset counter {counter}')
        return opened

    def snapshot(self):
        return {'minimum_clock_sim_s':self.MINIMUM_CLOCK_NS*1e-9,
            'required_continuous_health_sim_s':self.CONTINUOUS_HEALTH_NS*1e-9,
            'candidate_reset_counter':self.counter,'candidate_start_source_ns':self.start_ns,
            'latest_validated_source_ns':self.last_stamp_ns,
            'continuous_health_sim_s':((self.last_stamp_ns-self.start_ns)*1e-9
                if self.last_stamp_ns is not None and self.start_ns is not None else 0.)}
