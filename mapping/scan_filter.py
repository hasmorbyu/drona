"""Denoise locally continuous returns for SLAM only. Safety retains raw scans."""
from statistics import median


def denoise(ranges, low, high):
    result = list(ranges)
    for i in range(3, len(ranges)-3):
        window = ranges[i-3:i+4]
        if not all(low <= value <= high for value in window):
            continue
        # Keep depth discontinuities and isolated close returns outside
        # the simulated sensor's two-sigma band.
        centre = median(window)
        if max(window)-min(window) <= .10 and abs(centre-ranges[i]) <= .04:
            result[i] = centre
    return result


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node('rescue_scan_filter')
    publisher = node.create_publisher(LaserScan, '/drona/mapping/scan', 5)

    def callback(scan):
        scan.ranges = denoise(scan.ranges, scan.range_min, scan.range_max)
        publisher.publish(scan)

    node.create_subscription(LaserScan, '/drona/sensors/lidar', callback, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
