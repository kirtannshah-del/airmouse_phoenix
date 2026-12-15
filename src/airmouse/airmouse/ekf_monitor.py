"""ekf_monitor — decode ArduPilot EKF_STATUS_REPORT (MAVLink #193) from MAVROS' raw stream.

MAVROS has no plugin for this ArduPilot message, and /mavros/estimator_status stays empty on
ArduPilot. We read the raw packet from /uas1/mavlink_source and publish:

  /airmouse/ekf_flags  (std_msgs/UInt16)  raw EKF flags
  /airmouse/ekf_ready  (std_msgs/Bool)    True when the EKF has a usable position solution

Used by: takeoff readiness (never arm before ready) and later mission_manager
(SLAM ExternalNav lost -> CONST_POS_MODE / flags drop -> hover/fallback, CLAUDE.md §8).
"""
import struct

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from mavros_msgs.msg import Mavlink
from std_msgs.msg import Bool, UInt16

MSG_ID_EKF_STATUS_REPORT = 193

# EKF_STATUS_FLAGS (MAVLink ardupilotmega)
FLAGS = {
    1: 'ATTITUDE', 2: 'VELOCITY_HORIZ', 4: 'VELOCITY_VERT', 8: 'POS_HORIZ_REL',
    16: 'POS_HORIZ_ABS', 32: 'POS_VERT_ABS', 64: 'POS_VERT_AGL', 128: 'CONST_POS_MODE',
    256: 'PRED_POS_HORIZ_REL', 512: 'PRED_POS_HORIZ_ABS', 1024: 'UNINITIALIZED', 32768: 'GPS_GLITCH',
}
# GPS / ExternalNav mode: absolute horizontal position required
REQUIRED = 1 | 2 | 8 | 16 | 32          # attitude, horiz vel, rel+abs horiz pos, vert pos
FORBIDDEN = 128 | 1024                   # constant-position mode, uninitialised
# Optical-flow mode (GPS-denied): flow gives velocity -> only RELATIVE position exists.
# On the ground the flow sensor has no usable height, so accept the predicted relative position.
REQUIRED_FLOW = 1 | 2 | 32              # attitude, horiz velocity, vertical position (rangefinder)
REL_POS_FLOW = 8 | 256                  # POS_HORIZ_REL or PRED_POS_HORIZ_REL
FORBIDDEN_FLOW = 1024


def decode_flags(msg: Mavlink):
    raw = struct.pack(f'<{len(msg.payload64)}Q', *msg.payload64)
    raw = raw.ljust(22, b'\0')           # MAVLink2 trims trailing zero bytes
    # 5 x float variances (20 bytes), then uint16 flags
    return struct.unpack_from('<H', raw, 20)[0]


def describe(flags):
    return '|'.join(name for bit, name in FLAGS.items() if flags & bit) or 'none'


class EkfMonitor(Node):
    def __init__(self):
        super().__init__('ekf_monitor')
        self.flow_mode = self.declare_parameter('flow_mode', False).value
        self.pub_flags = self.create_publisher(UInt16, '/airmouse/ekf_flags', 10)
        self.pub_ready = self.create_publisher(Bool, '/airmouse/ekf_ready', 10)
        self.create_subscription(Mavlink, '/uas1/mavlink_source', self.on_mavlink,
                                 qos_profile_sensor_data)
        self.last = None
        self.get_logger().info(
            f'ekf_monitor up ({"optical-flow" if self.flow_mode else "absolute-position"} mode), '
            'waiting for EKF_STATUS_REPORT')

    def on_mavlink(self, msg):
        if msg.msgid != MSG_ID_EKF_STATUS_REPORT:
            return
        flags = decode_flags(msg)
        if self.flow_mode:
            ready = ((flags & REQUIRED_FLOW) == REQUIRED_FLOW and bool(flags & REL_POS_FLOW)
                     and not (flags & FORBIDDEN_FLOW))
        else:
            ready = (flags & REQUIRED) == REQUIRED and not (flags & FORBIDDEN)
        self.pub_flags.publish(UInt16(data=flags))
        self.pub_ready.publish(Bool(data=ready))
        if (flags, ready) != self.last:
            log = self.get_logger().info if ready else self.get_logger().warn
            log(f'EKF {"READY" if ready else "NOT READY"}: {describe(flags)} (0x{flags:04x})')
            self.last = (flags, ready)


def main():
    rclpy.init()
    node = EkfMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
