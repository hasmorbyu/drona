"""Denoise locally continuous returns for SLAM only. Safety retains raw scans."""
from statistics import median
import math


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


def wall_returns(ranges, low, high, increment):
    """Estimate the central ray of a locally continuous planar surface.

    On a straight wall r(theta) = d / cos(theta-normal). Symmetric
    inverse-range pairs cancel the unknown wall angle. Require support
    on both sides and retain discontinuities and isolated close objects.
    """
    result = denoise(ranges, low, high)
    half = 8
    weights = [2*math.cos(j*increment) for j in range(1,half+1)]
    for i in range(half, len(ranges)-half):
        centre = ranges[i]
        if not low <= centre <= min(high,2.5):
            continue
        estimates = []
        for j, weight in enumerate(weights,1):
            a,b = ranges[i-j],ranges[i+j]
            if not (low <= a <= high and low <= b <= high):
                break
            if max(abs(a-centre),abs(b-centre)) > .16:
                break
            estimates.append(weight*a*b/(a+b))
        if len(estimates) != half:
            continue
        fit = median(estimates)
        # On noisy walls reject an isolated spike only if seven symmetric
        # pairs agree. Keep coherent depth changes and clean narrow features.
        if (fit-centre > .025 and min(abs(ranges[i-1]-centre),abs(ranges[i+1]-centre)) < .012):
            result[i] = centre
            continue
        if abs(centre-fit) > .04:
            if (max(estimates)-min(estimates) < .018
                    or min(abs(ranges[i-1]-centre),abs(ranges[i+1]-centre)) < .025):
                continue
        if (abs(centre-fit) <= .07 and sum(abs(x-fit) <= .04 for x in estimates) >= 7
                and abs(median(estimates[:4])-median(estimates[4:])) <= .035):
            result[i] = fit
    return result


def mapping_ranges(ranges, low, high, increment):
    """Encode Gazebo +inf misses below the physical sensor limit for Karto.

    The mapping threshold sits below that limit so these rays provide
    traversal evidence without a hit at the far end. Invalid readings are
    never converted to valid ranges. Keep a wholly blind scan unchanged.
    """
    fitted = wall_returns(ranges, low, high, increment)
    if any(low <= value < high for value in ranges):
        return [high-.01 if value == math.inf else value for value in fitted]
    return fitted


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = rclpy.create_node('rescue_scan_filter')
    publisher = node.create_publisher(LaserScan, '/drona/mapping/scan', 5)

    def callback(scan):
        scan.ranges = mapping_ranges(scan.ranges, scan.range_min, scan.range_max, scan.angle_increment)
        publisher.publish(scan)

    node.create_subscription(LaserScan, '/drona/sensors/lidar', callback, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
