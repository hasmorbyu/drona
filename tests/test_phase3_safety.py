"""Meaningful pure safety-gate and measured-scan fixtures; no flight proof."""
from dataclasses import replace
import math
import unittest

from navigation.safety import (Limits, SampleStamp, SafetyState, assess,
    stopping_distance, travel_speed_limit, clearance_speed_limit, scan_clearance)


def healthy(**overrides):
    state=SafetyState(now_sim_s=10.,now_wall_s=100.,
        samples={k:SampleStamp(9.95,99.95) for k in ('odom','scan','tf','map','flow','range','innovation')},
        velocity_xy=(.1,0.),altitude_m=1.2,target_altitude_m=1.2,variance_xy=(.01,.01),
        authority_until_wall_s=100.15,clearance_m=.6,scan_distance_m=1.,flow_quality=200,
        range_m=1.475,innovation_ratio=.1,flags_ok=True,mapping_ready=True,tf_valid=True)
    return replace(state,**overrides)


class SafetyTests(unittest.TestCase):
    def test_healthy_and_corridor_stopping_bound(self):
        decision=assess(healthy())
        self.assertEqual(decision.action,'GO')
        self.assertGreater(decision.speed_limit_m_s,.25)
        self.assertLess(decision.speed_limit_m_s,.3)
        self.assertLessEqual(stopping_distance(decision.speed_limit_m_s),.6-Limits().reserved_radius_m+1e-12)

    def test_speed_inverse_and_all_reserves(self):
        limits=Limits()
        self.assertAlmostEqual(stopping_distance(.3),.21)
        self.assertAlmostEqual(limits.reserved_radius_m,.4125797253759853)
        for distance in (0.,.001,.02,.1,.21,1.):
            cap=travel_speed_limit(distance)
            self.assertLessEqual(stopping_distance(cap),distance+1e-12)
        self.assertEqual(clearance_speed_limit(.4),0.)
        for bad in (-1.,math.nan,math.inf):
            with self.assertRaises(ValueError):stopping_distance(bad)

    def test_missing_every_required_source_fails_closed(self):
        base=healthy()
        for name in base.samples:
            samples=dict(base.samples);del samples[name]
            with self.subTest(name=name):
                self.assertEqual(assess(replace(base,samples=samples)).reason,'MISSING_OR_INVALID_'+name.upper())
                self.assertEqual(assess(replace(base,samples=samples)).action,'LAND')

    def test_source_age_checked_in_both_clocks(self):
        base=healthy()
        for name in base.samples:
            for stamp in (SampleStamp(6.,99.9),SampleStamp(9.9,96.)):
                samples=dict(base.samples);samples[name]=stamp
                with self.subTest(name=name,stamp=stamp):
                    self.assertEqual(assess(replace(base,samples=samples)).action,'LAND')
                    self.assertEqual(assess(replace(base,samples=samples)).reason,'STALE_'+name.upper())
        samples=dict(base.samples);samples['map']=SampleStamp(8.,98.)
        self.assertEqual(assess(replace(base,samples=samples)).action,'GO')

    def test_future_clock_and_expired_authority(self):
        for stamp in (SampleStamp(11.,99.9),SampleStamp(9.9,101.)):
            s=healthy();samples=dict(s.samples);samples['odom']=stamp
            self.assertEqual(assess(replace(s,samples=samples)).reason,'FUTURE_ODOM')
        self.assertEqual(assess(healthy(authority_until_wall_s=100.)).reason,'AUTHORITY_EXPIRED')
        self.assertEqual(assess(healthy(now_sim_s=0.)).reason,'INVALID_CLOCK')

    def test_slam_tf_future_dating_is_explicit_and_bounded(self):
        base=healthy();samples=dict(base.samples);samples['tf']=SampleStamp(10.2,99.95)
        self.assertEqual(assess(replace(base,samples=samples)).action,'GO')
        samples['tf']=SampleStamp(10.26,99.95)
        self.assertEqual(assess(replace(base,samples=samples)).reason,'FUTURE_TF')
        samples=dict(base.samples);samples['odom']=SampleStamp(10.2,99.95)
        self.assertEqual(assess(replace(base,samples=samples)).reason,'FUTURE_ODOM')

    def test_reset_health_and_bad_tf(self):
        cases={'reset_latched':True,'clock_reset':True,'flags_ok':False,'mapping_ready':False,'tf_valid':False}
        for key,value in cases.items():
            with self.subTest(key=key):self.assertEqual(assess(healthy(**{key:value})).action,'LAND')
        self.assertEqual(assess(healthy(tf_valid='true')).reason,'INVALID_HEALTH_FLAGS')
        self.assertEqual(assess(healthy(tf_valid=False,airborne=False)).action,'HOLD')

    def test_altitude_velocity_covariance_flow_range_innovation(self):
        cases=[{'altitude_m':1.5},{'velocity_xy':(.36,0.)},{'variance_xy':(.251,.01)},
            {'variance_xy':(-.01,.01)},{'flow_quality':99},{'flow_quality':100.5},{'flow_quality':256},
            {'range_m':.01},{'range_m':5.},{'range_min_m':0.},{'innovation_ratio':1.01},
            {'innovation_ratio':-.1}]
        for change in cases:
            with self.subTest(change=change):self.assertEqual(assess(healthy(**change)).action,'LAND')
        for change in ({'altitude_m':math.nan},{'variance_xy':(math.inf,.01)},{'velocity_xy':(True,0.)}):
            self.assertEqual(assess(healthy(**change)).reason,'NONFINITE_OR_INVALID_STATE')
        self.assertEqual(assess(None).action,'LAND')

    def test_clearance_and_actual_stopping_fail_safe(self):
        self.assertEqual(assess(healthy(clearance_m=.4)).reason,'FOOTPRINT_OR_MARGIN_CLEARANCE')
        s=healthy(velocity_xy=(.3,0.))
        self.assertEqual(assess(s).reason,'STOPPING_CLEARANCE')
        self.assertEqual(assess(s).action,'HOLD')
        self.assertEqual(assess(healthy(scan_distance_m=.01)).reason,'STOPPING_CLEARANCE')
        self.assertEqual(assess(healthy(velocity_xy=(0.,0.),scan_distance_m=0.)).action,'HOLD')

    def test_phase_limits_cannot_silently_relax_margin_or_command_envelope(self):
        for overrides in ({'margin_m':.149},{'reaction_s':.19},{'max_speed_m_s':.31},
            {'acceleration_m_s2':.31},{'braking_m_s2':.31},{'max_yaw_rate_rad_s':.31},
            {'max_speed_m_s':math.nan}):
            with self.subTest(overrides=overrides):
                with self.assertRaises(ValueError):Limits(**overrides)

    def test_new_live_obstruction_holds_before_map_update(self):
        self.assertEqual(assess(healthy(route_scan_blocked=True)).reason,'LIVE_SCAN_BLOCKS_SEGMENT')
        self.assertEqual(assess(healthy(route_scan_blocked='true')).reason,'INVALID_HEALTH_FLAGS')

    def test_scan_forward_circle_and_turning_frame(self):
        ranges=[4.]*720;inc=2*math.pi/720
        ranges[0]=1.
        self.assertAlmostEqual(scan_clearance(ranges,0,inc,(.1,0),.02,4.,.4),.6)
        # Same obstacle behind the requested velocity does not constrain forward travel.
        self.assertGreater(scan_clearance(ranges,0,inc,(-.1,0),.02,4.,.4),3.)
        ranges=[4.]*720;ranges[180]=1.
        self.assertAlmostEqual(scan_clearance(ranges,0,inc,(0,.1),.02,4.,.4),.6)
        self.assertAlmostEqual(scan_clearance(ranges,0,inc,(0,0),.02,4.,.4),.6)

    def test_scan_side_collision_and_invalid_or_partial_data(self):
        inc=2*math.pi/720
        ranges=[4.]*720;ranges[180]=.3
        self.assertEqual(scan_clearance(ranges,0,inc,(.1,0),.02,4.,.4),0.)
        for bad in (math.nan,-math.inf,.01):
            ranges=[4.]*720;ranges[50]=bad
            self.assertEqual(scan_clearance(ranges,0,inc,(.1,0),.02,4.,.4),0.)
        self.assertEqual(scan_clearance([4.]*90,0,inc,(.1,0),.02,4.,.4),0.)
        self.assertEqual(scan_clearance([4.]*4,0,math.pi/2,(.1,0),.02,4.,.4),0.)
        self.assertEqual(scan_clearance([],0,inc,(.1,0),.02,4.,.4),0.)
        self.assertGreater(scan_clearance([math.inf]*720,0,inc,(.1,0),.02,4.,.4),3.)


if __name__=='__main__':unittest.main()
