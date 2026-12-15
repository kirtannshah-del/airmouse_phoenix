"""odom_tf — publish the flight controller's own estimate as ROS odometry.

  /mavros/local_position/pose  (EKF3: optical-flow velocity + rangefinder height, ENU)
      -> TF  odom -> base_link   (yaw only; 2D SLAM wants a level base frame)
      -> /odom (nav_msgs/Odometry)

slam_toolbox then publishes map -> odom, correcting the flow drift with LiDAR scan matching.
Republished at a fixed rate with "now" stamps so SLAM's TF lookups never extrapolate.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class OdomTF(Node):
    def __init__(self):
        super().__init__('odom_tf')
        self.rate = self.declare_parameter('rate_hz', 30.0).value
        self.tfb = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, '/odom', 10)
        self.pose = None
        self.t_rx = None
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.on_pose,
                                 qos_profile_sensor_data)
        self.create_timer(1.0 / self.rate, self.tick)

    def on_pose(self, m):
        self.pose, self.t_rx = m.pose, self.get_clock().now()

    def tick(self):
        if self.pose is None or (self.get_clock().now() - self.t_rx).nanoseconds > 1e9:
            return                                   # stale: publish nothing rather than lie
        p, yaw = self.pose.position, yaw_of(self.pose.orientation)
        now = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, 'odom', 'base_link'
        t.transform.translation.x, t.transform.translation.y = p.x, p.y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.tfb.sendTransform(t)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, 'odom', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = p.x, p.y, p.z
        o.pose.pose.orientation = t.transform.rotation
        self.pub.publish(o)


def main():
    rclpy.init()
    n = OdomTF()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
