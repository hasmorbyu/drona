"""Unit checks for failure detection; fixtures are NOT runtime sensor evidence."""
import math
from types import SimpleNamespace as N
import unittest
from sensor_health import Stream, validate_observation


def scan(stamp=1.0, ranges=None, frame='lidar_link'):
    return N(header=N(stamp=N(sec=int(stamp), nanosec=int((stamp % 1)*1e9)), frame_id=frame),
             angle_min=0.,angle_max=1.,angle_increment=.5,time_increment=0.,scan_time=.1,
             range_min=0.1, range_max=10., ranges=[1., 2., math.inf] if ranges is None else ranges)


def image():
    msg = scan(frame='camera_link')
    msg.encoding, msg.width, msg.height, msg.step, msg.data = 'rgb8', 4, 2, 12, bytes(24)
    return msg


class SensorChecks(unittest.TestCase):
    def test_valid_scan(self):
        self.assertEqual(validate_observation('scan', scan(), 'lidar_link'), 1.)

    def test_missing_wrong_frame(self):
        for frame in ['', 'base_link', 'world']:
            with self.assertRaisesRegex(ValueError, 'frame'):
                validate_observation('scan', scan(frame=frame), 'lidar_link')

    def test_no_useful_ranges(self):
        for ranges in [[], [math.inf], [math.nan], [-math.inf], [0.01], [11.]]:
            with self.assertRaises(ValueError):
                validate_observation('scan', scan(ranges=ranges), 'lidar_link')

    def test_reject_bad_mixed_ranges(self):
        for bad in [math.nan, -math.inf, -1., 100.]:
            with self.assertRaises(ValueError):
                validate_observation('scan', scan(ranges=[1., bad]), 'lidar_link')

    def test_nonfinite_scan_metadata_rejected(self):
        for key in ['angle_min','angle_max','angle_increment','time_increment','scan_time']:
            msg=scan()
            setattr(msg,key,math.nan)
            with self.assertRaisesRegex(ValueError,'nonfinite scan'):
                validate_observation('scan',msg,'lidar_link')

    def test_bad_limits(self):
        msg = scan()
        msg.range_max = msg.range_min
        with self.assertRaises(ValueError):
            validate_observation('scan', msg, 'lidar_link')

    def test_valid_image(self):
        validate_observation('image', image(), 'camera_link')

    def test_reject_truncated_image(self):
        msg = image()
        msg.data = bytes(23)
        with self.assertRaisesRegex(ValueError, 'data size'):
            validate_observation('image', msg, 'camera_link')

    def test_reject_stride_and_encoding(self):
        msg = image()
        msg.step = 1
        with self.assertRaises(ValueError):
            validate_observation('image', msg, 'camera_link')
        msg.encoding = 'invented'
        with self.assertRaises(ValueError):
            validate_observation('image', msg, 'camera_link')

    def test_camera_info_intrinsics_and_nonfinite_rejected(self):
        msg = scan(frame='camera_link')
        msg.width, msg.height = 1280, 720
        msg.k = [640.,0.,640.,0.,640.,360.,0.,0.,1.]
        msg.d, msg.r, msg.p = [], [1.,0.,0.,0.,1.,0.,0.,0.,1.], [1.]*12
        validate_observation('camera_info',msg,'camera_link')
        msg.k[0] = 0
        with self.assertRaises(ValueError):
            validate_observation('camera_info',msg,'camera_link')
        msg.k[0] = 640.
        msg.p[0] = math.nan
        with self.assertRaises(ValueError):
            validate_observation('camera_info',msg,'camera_link')

    def test_missing_sensor_fails(self):
        stream = Stream('lidar_link', 'scan')
        self.assertFalse(stream.summary(5, 5, 1, 2)['pass'])

    def test_freshness_and_clock_required(self):
        stream = Stream('lidar_link', 'scan')
        stream.observe(scan(1), 100)
        stream.observe(scan(2), 101)
        self.assertTrue(stream.summary(101, 2, 1, 2)['pass'])
        self.assertFalse(stream.summary(103, 2, 1, 2)['pass'])
        self.assertFalse(stream.summary(101, None, 1, 2)['pass'])
        self.assertFalse(stream.summary(101, 10, 1, 2)['pass'])

    def test_interrupted_stream_does_not_pass_on_recent_final_packet(self):
        stream=Stream('lidar_link','scan')
        stream.observe(scan(1),100)
        stream.observe(scan(3),102)
        self.assertFalse(stream.summary(102,3,1,2)['pass'])

    def test_timestamp_reset_and_stall_fail(self):
        for stamp in [1, 0]:
            stream = Stream('lidar_link', 'scan')
            stream.observe(scan(1), 100)
            stream.observe(scan(stamp), 101)
            self.assertFalse(stream.summary(101, 1, 1, 2)['pass'])
            self.assertTrue(stream.errors)


if __name__ == '__main__':
    unittest.main()
