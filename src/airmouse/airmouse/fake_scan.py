"""fake_scan — synthetic RPLIDAR-like scan of a 1 m corridor with a wall ahead.

The 'drone' sits in the middle of a corridor (walls 0.5 m left/right) and an end wall
`wall_ahead` metres in front. Change it live:
    ros2 param set /fake_scan wall_ahead 0.4
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class FakeScan(Node):
    def __init__(self):
        super().__init__('fake_scan')
        self.declare_parameter('wall_ahead', 3.0)
        self.declare_parameter('half_width', 0.5)
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.n = 360
        self.create_timer(0.1, self.tick)  # 10 Hz like RPLIDAR C1

    def tick(self):
        ahead = self.get_parameter('wall_ahead').value
        hw = self.get_parameter('half_width').value
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'laser_link'
        m.angle_min, m.angle_max = -math.pi, math.pi
        m.angle_increment = 2 * math.pi / self.n
        m.range_min, m.range_max = 0.05, 12.0
        m.scan_time = m.time_increment = 0.0
        ranges = []
        for i in range(self.n):
            a = m.angle_min + i * m.angle_increment
            c, s = math.cos(a), math.sin(a)
            r = math.inf
            if abs(s) > 1e-6:
                r = min(r, hw / abs(s))          # side walls
            if c > 1e-6:
                r = min(r, ahead / c)            # end wall in front
            ranges.append(min(r, m.range_max))
        m.ranges = ranges
        self.pub.publish(m)


def main():
    rclpy.init()
    node = FakeScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
