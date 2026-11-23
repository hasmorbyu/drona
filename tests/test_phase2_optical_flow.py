"""Actual linked image-processing library tests; no simulator-state substitution."""
from pathlib import Path
import json
import math
import shutil
import subprocess
import unittest

ROOT=Path(__file__).resolve().parents[1]


class OpticalFlowRegression(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        prefix=ROOT/'.cache/PX4-Autopilot/build/px4_sitl_default/OpticalFlow/install'
        if not shutil.which('c++') or not (prefix/'include/flow_opencv.hpp').exists():
            raise unittest.SkipTest('native pinned OpticalFlow dependency not built')
        output=ROOT/'.cache/phase2/flow_regression';output.parent.mkdir(parents=True,exist_ok=True)
        flags=subprocess.check_output(['pkg-config','--cflags','--libs','opencv4'],text=True).split()
        subprocess.run(['c++','-std=c++17',str(ROOT/'tests/fixtures/flow_regression.cpp'),
            '-I'+str(prefix/'include'),'-L'+str(prefix/'lib'),'-Wl,-rpath,'+str(prefix/'lib'),
            '-lOpticalFlow',*flags,'-o',str(output)],check=True,capture_output=True,timeout=30)
        cls.binary=output
        rotation_output=ROOT/'.cache/phase2/flow_rotation_regression'
        subprocess.run(['c++','-std=c++17',str(ROOT/'tests/fixtures/flow_rotation_regression.cpp'),
            '-I'+str(prefix/'include'),'-L'+str(prefix/'lib'),'-Wl,-rpath,'+str(prefix/'lib'),
            '-lOpticalFlow',*flags,'-o',str(rotation_output)],check=True,capture_output=True,timeout=30)
        cls.rotation_binary=rotation_output

    def records(self,mode):
        text=subprocess.check_output([str(self.binary),str(mode)],text=True,timeout=10)
        return [list(map(float,line.split())) for line in text.splitlines() if line.strip()]

    def test_stationary_textured_frames_have_tracked_zero_motion(self):
        records=[r for r in self.records(0) if r[0]>=0][2:]
        self.assertGreaterEqual(len(records),5)
        self.assertTrue(all(r[0]>=100 and abs(r[2])<1e-6 and abs(r[3])<1e-6 for r in records))

    def test_blank_frames_remain_zero_quality(self):
        self.assertTrue(all(r[0] in (-1,0) for r in self.records(1)))

    def test_translated_texture_retains_measured_motion(self):
        records=[r for r in self.records(2)[4:] if r[0]>=100]
        self.assertGreaterEqual(len(records),5)
        self.assertTrue(all(.001<r[2]<.02 and .001<r[3]<.02 and r[1]>0 for r in records))

    def transformed_records(self,degrees=0,dx=0,dy=0,center=50,mode='default',seed=71):
        result=subprocess.run([str(self.rotation_binary),str(degrees),str(dx),str(dy),
            str(seed),str(center),'-','-',mode],check=True,capture_output=True,text=True,timeout=15)
        records=[json.loads(line) for line in result.stdout.splitlines() if line.startswith('{')]
        limiter=next(row for row in records if row.get('kind')=='limiter')
        self.assertGreater(limiter['sentinel_frames'],0,'nonpublication sentinel must stay -1')
        return [row for row in records if 'phase' in row]

    def assert_motion_accuracy(self,records,integrated_tolerance=.02):
        motion=[row for row in records if row['phase'] in ('motion','settle')]
        usable=[row for row in motion if row['quality']>=100]
        self.assertGreaterEqual(len(usable),.9*len(motion),'rejecting all rotation cannot satisfy accuracy')
        measured=[sum(row['flow_rad'][axis] for row in usable) for axis in range(2)]
        expected=[sum(row['expected_center_flow_rad'][axis] for row in usable) for axis in range(2)]
        self.assertLess(math.hypot(measured[0]-expected[0],measured[1]-expected[1]),integrated_tolerance)
        self.assertTrue(all(math.hypot(row['flow_rad'][0]-row['expected_center_flow_rad'][0],
            row['flow_rad'][1]-row['expected_center_flow_rad'][1])<.002 for row in usable))
        return measured,expected

    def test_centered_rotations_do_not_become_centroid_translation(self):
        # Independent pixel-warp fixtures, never simulator ground-truth control.
        # The cumulative .02rad budget is ~2.6px over90degrees and rejects the
        # previously measured .17-.26rad centroid error without hiding all data.
        for degrees in [-2,-1,-.25,.25,1,2]:
            with self.subTest(degrees=degrees):
                measured,expected=self.assert_motion_accuracy(self.transformed_records(degrees))
                self.assertLess(math.hypot(*expected),1e-10)

    def test_explicit_camera_principal_point_is_used(self):
        # The larger offset ensures that ignoring calibration cannot pass a
        # tolerance intended for KLT/interpolation error. Also exercise49.5.
        for center in [49.5,35]:
            with self.subTest(principal=center):
                measured,expected=self.assert_motion_accuracy(
                    self.transformed_records(1,center=center,mode='configured'))
                self.assertLess(math.hypot(*expected),1e-10)

    def test_combined_rotation_and_translation_retains_center_translation(self):
        measured,expected=self.assert_motion_accuracy(self.transformed_records(1,.2,.15))
        self.assertGreater(math.hypot(*expected),.1)
        self.assertGreater(math.hypot(*measured),.1)

    def test_translation_only_control_remains_accurate(self):
        self.assert_motion_accuracy(self.transformed_records(0,.2,.15),integrated_tolerance=.002)

    def test_camera_tilt_center_motion_remains_available_for_gyro_compensation(self):
        # A5degree camera-axis tilt has real principal-point motion: blindly
        # discarding all rotational flow would break EKF gyro compensation.
        measured,expected=self.assert_motion_accuracy(
            self.transformed_records(.1,mode='tilt'),integrated_tolerance=.002)
        self.assertAlmostEqual(expected[0],math.radians(5),places=5)
        self.assertGreater(measured[0],.08)

    def test_missing_insufficient_and_line_like_geometry_remain_invalid(self):
        for mode in ['blank','insufficient','degenerate']:
            with self.subTest(mode=mode):
                records=self.transformed_records(0,.2,.15,mode=mode)
                self.assertTrue(all(row['quality']==0 for row in records))
                self.assertTrue(all(abs(value)<1e-12 for row in records for value in row['flow_rad']))
                if mode!='blank':
                    self.assertGreater(max(row['raw_full_frame_fast_corners'] for row in records),8,
                        'negative geometry fixture must contain visible corner texture')

    def test_invalid_frame_invalidates_whole_window_then_clean_window_recovers(self):
        records=self.transformed_records(0,.2,.15,mode='gap')
        by_frame={row['frame']:row for row in records}
        self.assertGreaterEqual(by_frame[17]['quality'],100)
        # Blank frame20, reacquisition21, and valid measurements22/23 share
        # this publication window. Its partial integral must remain invalid.
        self.assertEqual(by_frame[23]['quality'],0)
        self.assertEqual(by_frame[23]['flow_rad'],[0,0])
        self.assertGreater(math.hypot(*by_frame[23]['expected_center_flow_rad']),0)
        self.assertGreaterEqual(by_frame[29]['quality'],100)
        self.assertLess(math.hypot(
            by_frame[29]['flow_rad'][0]-by_frame[29]['expected_center_flow_rad'][0],
            by_frame[29]['flow_rad'][1]-by_frame[29]['expected_center_flow_rad'][1]),.002)

if __name__=='__main__':unittest.main()
