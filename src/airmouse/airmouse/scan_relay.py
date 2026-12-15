"""scan_relay — clean up the simulated LiDARs for ROS.

  /airmouse/scan        (LaserScan from Gazebo, 360 deg)  ->  /scan            (frame laser_link)
  /airmouse/down_range  (1-beam LaserScan, pointing down) ->  /airmouse/height (sensor_msgs/Range)

Why restamp: Gazebo stamps with SIM time, MAVROS/TF use wall time. Everything in this stack runs
on wall time (use_sim_time=false), so scans get "now" when they arrive.
Also drops returns closer than min_range (own frame / props) and beyond max_range (CLAUDE.md §7).
On the real drone this node is replaced by sllidar_ros2 + the FC's own rangefinder.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Range


class ScanRelay(Node):
    def __init__(self):
        super().__init__('scan_relay')
        self.min_r = self.declare_parameter('min_range', 0.30).value
        self.max_r = self.declare_parameter('max_range', 10.0).value
        self.frame = self.declare_parameter('frame_id', 'laser_link').value
        self.pub_scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.pub_h = self.create_publisher(Range, '/airmouse/height', 10)
        self.create_subscription(LaserScan, '/airmouse/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/airmouse/down_range', self.on_down, qos_profile_sensor_data)

    def on_scan(self, m):
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.frame
        m.range_min, m.range_max = self.min_r, self.max_r
        m.ranges = [r if self.min_r <= r <= self.max_r else math.inf for r in m.ranges]
        self.pub_scan.publish(m)

    def on_down(self, m):
        r = Range()
        r.header.stamp = self.get_clock().now().to_msg()
        r.header.frame_id = 'range_link'
        r.radiation_type = Range.INFRARED
        r.field_of_view = 0.035          # TF-Luna ~2 deg
        r.min_range, r.max_range = 0.05, 8.0
        r.range = m.ranges[0] if m.ranges else math.inf
        self.pub_h.publish(r)


def main():
    rclpy.init()
    n = ScanRelay()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
