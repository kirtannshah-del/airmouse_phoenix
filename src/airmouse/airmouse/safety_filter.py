"""safety_filter — last software gate between the explorer and the flight controller.

In:  /scan (LaserScan, base_link-ish frame), /airmouse/cmd_vel (Twist, body frame: x fwd, y left)
Out: /mavros/setpoint_velocity/cmd_vel (TwistStamped, body frame)

Rules (CLAUDE.md §5, §7):
  * Swept path: obstacles inside the drone's travel corridor slow it linearly from
    slow_distance down to zero at stop_distance (walls beside a 1 m corridor are ignored).
  * Hard bubble: no velocity component toward anything closer than bubble_radius.
  * Clamp linear speed, yaw rate, and acceleration.
  * Stale scan while commanded -> publish zero velocity (hover).
  * Commands stop -> zero velocity for stop_tail seconds, then go silent so ArduPilot's own
    modes (TAKEOFF, LAND, position hold) are never overridden by our setpoints.
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import LaserScan


class SafetyFilter(Node):
    def __init__(self):
        super().__init__('safety_filter')
        p = self.declare_parameter
        self.radius = p('drone_radius', 0.225).value        # m, half of 45 cm incl. guards
        self.margin = p('path_margin', 0.1).value           # m, extra side clearance for swept path
        self.stop = p('stop_distance', 0.5).value           # m, along path: speed -> 0
        self.slow = p('slow_distance', 1.0).value           # m, along path: start slowing
        self.bubble = p('bubble_radius', 0.35).value        # m, hard bubble from centre (~12 cm gap)
        self.repel_r = p('repel_radius', 0.40).value        # m, push away from anything closer than this
        self.repel_gain = p('repel_gain', 1.5).value        # m/s per m inside repel_radius (0 = off)
        self.repel_max = p('repel_max_speed', 0.15).value   # m/s
        self.max_lin = p('max_linear_speed', 0.6).value     # m/s
        self.max_vz = p('max_vertical_speed', 0.3).value    # m/s
        self.max_yaw = p('max_yaw_rate', math.radians(30)).value  # rad/s
        self.max_acc = p('max_accel', 0.5).value            # m/s^2
        self.min_rng = p('min_valid_range', 0.3).value      # ignore own frame
        self.max_rng = p('max_valid_range', 8.0).value      # ignore tilt artefacts
        self.scan_timeout = p('scan_timeout', 0.5).value    # s
        self.cmd_timeout = p('cmd_timeout', 0.5).value      # s
        self.stop_tail = p('stop_tail', 1.0).value          # s of zero-velocity after commands stop
        rate = p('rate_hz', 20.0).value
        out_topic = p('output_topic', '/mavros/setpoint_velocity/cmd_vel').value
        # '/scan_fused' when the depth camera is running: the LiDAR scan with the camera's low obstacles in it
        scan_topic = p('scan_topic', '/scan').value

        self.scan = None
        self.scan_t = None
        self.cmd = Twist()
        self.cmd_t = None
        self.last = (0.0, 0.0)  # last commanded vx, vy (for accel limit)
        self.dt = 1.0 / rate
        self.last_reason = None

        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, '/airmouse/cmd_vel', self.on_cmd, 10)
        # SIM ONLY: Gazebo's raw scan carries simulation time. The simulator runs slower than the computer's
        # clock (0.27x with the 3D window, 0.46x without, measured 2026-11-10), and this node's timer runs on the
        # computer's clock — so the acceleration limit per tick must be scaled by that ratio, otherwise the
        # drone accelerates 2-4x harder in sim than max_accel says (and than it will on the real drone).
        # On the real drone this topic does not exist and the ratio stays 1.
        self.rtf, self.sim_t, self.sim_w = 1.0, None, None
        self.create_subscription(LaserScan, '/airmouse/scan', self.on_sim_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(TwistStamped, out_topic, 10)
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(
            f'safety_filter up: stop={self.stop} m, slow={self.slow} m, bubble={self.bubble} m, '
            f'max_lin={self.max_lin} m/s, out={out_topic}')

    def on_scan(self, msg):
        self.scan, self.scan_t = msg, self.get_clock().now()

    def on_sim_scan(self, m):
        t, w = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, time.time()
        if self.sim_t is not None and w > self.sim_w and t > self.sim_t:
            self.rtf = 0.8 * self.rtf + 0.2 * min(2.0, (t - self.sim_t) / (w - self.sim_w))
        self.sim_t, self.sim_w = t, w

    def on_cmd(self, msg):
        self.cmd, self.cmd_t = msg, self.get_clock().now()

    def age(self, t):
        return math.inf if t is None else (self.get_clock().now() - t).nanoseconds * 1e-9

    def obstacles(self):
        """Yield (distance, unit_x, unit_y) for every valid scan return."""
        s = self.scan
        for i, r in enumerate(s.ranges):
            if not math.isfinite(r) or r < self.min_rng or r > self.max_rng:
                continue
            a = s.angle_min + i * s.angle_increment
            yield r, math.cos(a), math.sin(a)

    def swept_allowed(self, pts, vx, vy):
        """Swept-path check for one velocity: obstacles inside the drone's travel corridor
        (width = hull + margin) limit the speed by their distance ALONG the path."""
        speed = math.hypot(vx, vy)
        if speed < 1e-3:
            return 0.0, 0.0
        hx, hy = vx / speed, vy / speed
        half_width = self.radius + self.margin
        allowed = speed
        for d, ux, uy in pts:
            if d < half_width + 0.02:
                # already beside the body (e.g. drifted close to a side wall): not "ahead of us".
                # The hard bubble removes only the velocity component TOWARDS it, so the drone can still
                # slide along or away from the wall. (Counting it here froze the drone: SITL 2026-11-08.)
                continue
            px, py = d * ux, d * uy
            along = px * hx + py * hy
            if along <= 0.0 or abs(px * hy - py * hx) > half_width:
                continue  # behind us, or beside the path
            frac = (along - self.stop) / (self.slow - self.stop)
            allowed = min(allowed, self.max_lin * max(0.0, min(1.0, frac)))
        return hx * allowed, hy * allowed

    def limit_toward_obstacles(self, vx, vy):
        """Two checks:
        1. Swept path: only obstacles inside the drone's travel corridor (width = hull + margin)
           limit speed, based on their distance ALONG the path. Walls beside a 1 m corridor
           are outside the path and don't slow us down.
        2. Hard bubble: remove any velocity component toward something closer than bubble_radius.
        """
        pts = list(self.obstacles())
        nearest = min((d for d, _, _ in pts), default=math.inf)

        speed = math.hypot(vx, vy)
        if speed > 1e-3:
            # (A "slide" variant — pass the forward or sideways part alone when the combined direction is
            # blocked — was tried 2026-11-09 and REVERTED: it let the drone slide sideways up to side walls,
            # 23 near-touches and a run of blocked doorways in one corridor, 61.8 % vs 79.1 % without it.)
            vx, vy = self.swept_allowed(pts, vx, vy)

        for d, ux, uy in pts:
            if d < self.bubble:
                toward = vx * ux + vy * uy
                if toward > 0.0:
                    vx -= toward * ux
                    vy -= toward * uy
        # 3. Gentle push AWAY from anything inside repel_radius. The bubble only stops motion towards a wall;
        #    drift, wind or a wrong position estimate could still leave the drone parked 0.30 m from it (9
        #    near-touches on the 15x15, 2026-11-09). Walls on both sides of a centred drone cancel out.
        if self.repel_gain > 0.0:
            px = py = 0.0
            for d, ux, uy in pts:
                if d < self.repel_r:
                    px -= ux * (self.repel_r - d)
                    py -= uy * (self.repel_r - d)
            n = math.hypot(px, py)
            if n > 1e-6:
                # the per-point sum grows with the number of returns: use only its direction, and scale the
                # push by how deep the nearest return is inside repel_radius
                push = min(self.repel_max, self.repel_gain * max(0.0, self.repel_r - nearest))
                vx += push * px / n
                vy += push * py / n
        return vx, vy, nearest

    def tick(self):
        out = TwistStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'

        # Only publish while someone is commanding us (+ a short zero-velocity tail to stop).
        # Publishing zeros all the time would override ArduPilot's own TAKEOFF/LAND in GUIDED
        # (found in SITL 2026-11-06: drone armed, never climbed, auto-disarmed).
        cmd_age = self.age(self.cmd_t)
        if cmd_age > self.cmd_timeout + self.stop_tail:
            if self.last_reason != 'idle':
                self.get_logger().info('idle: no commands, not publishing (FC holds position)')
                self.last_reason = 'idle'
            self.last = (0.0, 0.0)
            return

        if self.age(self.scan_t) > self.scan_timeout:
            reason = 'STALE SCAN -> hover'
        elif cmd_age > self.cmd_timeout:
            reason = 'commands stopped -> zero velocity'
        else:
            reason = None

        if reason:
            vx = vy = 0.0
            out.twist = Twist()
            nearest = math.nan
        else:
            c = self.cmd
            vx, vy = c.linear.x, c.linear.y
            # 1. speed clamp
            sp = math.hypot(vx, vy)
            if sp > self.max_lin:
                vx, vy = vx * self.max_lin / sp, vy * self.max_lin / sp
            # 2. obstacle bubble / slow zone
            vx, vy, nearest = self.limit_toward_obstacles(vx, vy)
            # 3. acceleration limit
            dv_max = self.max_acc * self.dt * self.rtf      # rtf = 1 on the real drone
            dvx, dvy = vx - self.last[0], vy - self.last[1]
            dv = math.hypot(dvx, dvy)
            if dv > dv_max:
                vx = self.last[0] + dvx * dv_max / dv
                vy = self.last[1] + dvy * dv_max / dv
            out.twist.linear.x, out.twist.linear.y = vx, vy
            out.twist.linear.z = max(-self.max_vz, min(self.max_vz, c.linear.z))
            out.twist.angular.z = max(-self.max_yaw, min(self.max_yaw, c.angular.z))

        self.last = (vx, vy)
        self.pub.publish(out)

        if reason != self.last_reason:
            self.get_logger().warn(reason) if reason else self.get_logger().info('commands flowing')
            self.last_reason = reason
        self.get_logger().info(
            f'nearest={nearest:.2f} m  cmd=({self.cmd.linear.x:+.2f},{self.cmd.linear.y:+.2f})'
            f'  out=({vx:+.2f},{vy:+.2f})',
            throttle_duration_sec=1.0)


def main():
    rclpy.init()
    node = SafetyFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Leave the drone hovering, never with a stale velocity.
        if rclpy.ok():
            node.pub.publish(TwistStamped())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
