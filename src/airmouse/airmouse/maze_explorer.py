"""maze_explorer — autonomous NIDAR-style mission: take off, visit every reachable 1 m cell, come back to
the launch pad by the shortest known route, land, save + score the map.

Perception (nothing else is used in flight):
  * the live SLAM map (/map from slam_toolbox) + TF map->base_link  -> where am I, what does the map show
  * the raw 2D LiDAR scan (/scan)                                    -> close-range check of each cell edge
Prior knowledge: only what NIDAR gives teams — arena size, 1 m cells, entry cell, launch pad
(<world>.arena.json). Ground truth (<world>.truth.json) is read ONLY after landing, for scoring.

How walls are decided ("two independent checks"):
  1. At every newly visited cell the drone hovers at the centre and points four narrow LiDAR "rays"
     (+-8 deg) at the four edges. Wall at ~0.5 m -> WALL; nothing for > ~1.05 m -> OPEN. This does not
     depend on the map being perfectly aligned. Ambiguous -> nudge 0.25 m towards that edge and look again.
  2. Edges never seen up close are read from the SLAM map with a coverage test (a wall must cover >= 50 %
     of the edge; one stray pixel or the end of a crossing wall cannot close a doorway), after the 1 m grid
     is aligned to the walls in the map (grid_tools.fit_grid: small rotation + shift).
  An edge the drone has flown through is OPEN, full stop.

How it moves:
  * next cell: straight, left, right — first unvisited neighbour with an OPEN edge (depth-first flavour)
  * none left here: A* to the nearest frontier (visited cell with an OPEN edge to an unvisited cell)
  * no frontier: re-check every WALL between a visited and an unvisited cell once (fly there, look again)
  * nothing left: A* home to the entry cell, out to the pad, LAND.

Time: all mission timing uses SIMULATION time when Gazebo is running (stamps of the raw Gazebo scan),
so "flight time" in the report is the real-world flight time. On the real drone it is the normal clock.

Commands:  /airmouse/cmd_vel (body frame) -> safety_filter -> MAVROS (BODY_NED) -> ArduPilot GUIDED

State machine:
  WAIT_LINK -> WAIT_EKF -> WAIT_SLAM -> GUIDED -> ARM_TAKEOFF -> CLIMB -> EXPLORE -> LAND -> LANDING -> DONE
"""
import json
import math
import os
import subprocess
import time
from datetime import datetime

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Point, PoseStamped, Twist
from geographic_msgs.msg import GeoPointStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, MessageInterval, SetMode
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, ColorRGBA, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from airmouse import grid_tools as gt


def rot(x, y, a):
    c, s = math.cos(a), math.sin(a)
    return c * x - s * y, s * x + c * y


def ekey(a, b):
    return gt.edge_key(a, b)


class MazeExplorer(Node):
    def __init__(self):
        super().__init__('maze_explorer')
        P = self.declare_parameter
        self.arena_file = P('arena_file', '').value
        self.truth_file = P('truth_file', '').value
        self.alt = P('altitude', 1.1).value
        self.v_new = P('speed_new', 0.35).value          # first visit (careful mapping)
        self.v_known = P('speed_known', 0.5).value       # through known cells (A* routes)
        self.tol = P('arrive_tolerance', 0.15).value
        self.max_explore_s = P('max_explore_s', 0.0).value   # flight-time budget (sim/real s), 0 = none
        self.stuck_s = P('stuck_s', 8.0).value               # no progress this long (sim/real s)
        self.measure_scans = P('measure_scans', 6).value     # scans averaged per edge check
        self.ray_half_deg = P('ray_half_angle_deg', 8.0).value
        # 0.12 m, not 0.25: a closer look must stay outside the LiDAR's blind zone (readings < 0.30 m are
        # dropped as "nothing there") — at 0.25 m a real wall vanished and was voted OPEN (15x15, 2026-11-09)
        self.nudge_dist = P('nudge_distance', 0.12).value
        self.max_rechecks = P('max_rechecks', 40).value
        self.align_grid = P('align_grid', True).value
        self.perimeter_walls = P('perimeter_walls', True).value
        self.lidar_centering = P('lidar_centering', True).value   # centre between side walls with the LiDAR
        self.wall_t = P('wall_thickness', 0.02).value             # arena wall panels (m); arena file overrides
        self.avoid_obstacles = P('avoid_obstacles', True).value   # sliding-window gap finder
        self.gap_half_width = P('gap_half_width', 0.34).value     # = safety_filter bubble (sim iris; AirMouse ~0.26)
        self.gap_max_offset = P('gap_max_offset', 0.5).value      # furthest sideways slide (m)
        self.dodging = False
        self.touch_dist = P('touch_distance', 0.33).value         # rotor reach from the centre (sim iris)
        self.touches, self.in_touch, self.closest = 0, False, math.inf
        self.give_up_tries = P('give_up_tries', 4).value          # failed passes before a doorway is abandoned
        self.grid_snap = P('grid_snap', True).value               # correct position from live scan vs 1 m grid
        self.snap_radius = P('snap_radius', 2.5).value            # use scan points within this range (m)
        self.snap_alpha = P('snap_alpha', 0.3).value              # share of each measured offset applied
        self.snap, self._snap_logged = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]
        self.settle_s = P('settle_s', 1.0).value                  # hover at corners / before retries (s)
        self.settle_next, self.settle_t0, self.settle_fits0, self.snap_fits = False, 0.0, 0, 0
        self.n_settles = self.n_wall_arrivals = self.n_wall_checks = 0
        self.track_walls = P('track_walls', True).value          # cross-track + yaw from side walls while moving
        self.track_gain = P('track_gain', 0.2).value             # share of each measured offset applied per scan
        self.n_track = self.n_track_rej = 0
        self._wall_check = None                                  # (cur, target) already re-checked by a hover
        self.face_travel = P('face_travel', 'new').value          # 'off' | 'new' | 'all' (camera heading)
        self.yaw_rate = P('yaw_rate', 0.4).value                  # rad/s max turn rate
        self.gz_markers = P('gz_markers', True).value
        # camera (optional): LiDAR scan with the depth camera's low obstacles written in (depth_obstacles);
        # used ONLY by the sliding-window avoidance. Walls, grid snap and the wall checks stay pure LiDAR.
        self.avoid_topic = P('avoid_scan_topic', '').value
        self.scan_av, self.scan_av_t = None, 0.0
        self.survivors, self.cam_obstacles, self.cam_frames = [], [], 0
        # look before entering: the camera cannot see the floor under the drone (nearest visible floor ~1.2 m
        # ahead) and the turn towards a new cell is made while moving, so a cell could be entered and flown
        # over without its floor ever being in view (15x15 camera run 2026-11-10: survivor in (13,13) missed,
        # 0 % of that cell seen). If the survivor detector reports less than look_cov of the target cell's
        # floor seen, turn towards it and hover look_s BEFORE the move. Needs the detector's coverage map.
        self.look_first = P('look_first', False).value
        self.look_cov = P('look_cov', 0.2).value
        self.look_s = P('look_s', 1.2).value
        self.cam_cov, self.looked, self.n_looks = '', set(), 0
        self.look_t0, self.look_ok_t, self.look_next = 0.0, None, 'MOVE'
        # room look: a cell diagonally across an open 2x2 block is seen best from here (1.4 m away, all of it
        # in view); done once per cell while less than room_cov of its floor has been seen
        self.room_cov = P('room_cov', 0.6).value
        self.looked_diag, self.n_room_looks = set(), 0
        self.n_side_arrivals = self.n_resyncs = 0
        self.out_root = os.path.expanduser(P('output_dir', '~/airmouse_ws/runs').value)

        a = json.load(open(self.arena_file))
        self.W, self.H = a['size']
        self.entry = tuple(a['entry'])
        self.pad = tuple(a['pad'])
        self.w0 = tuple(a['start_world'])
        self.psi_w = a['start_yaw_world']
        self.wall_t = a.get('wall_thickness', self.wall_t)
        self.heading = self.psi_w                    # commanded heading (start: facing into the arena)
        self.face = 0.5 - self.wall_t / 2.0          # wall face distance from a cell's centre line
        self.world_name = os.path.basename(self.arena_file).split('.')[0]

        # ROS I/O
        self.tf = Buffer(cache_time=Duration(seconds=30))
        TransformListener(self.tf, self)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        self.create_subscription(Bool, '/airmouse/ekf_ready', self.on_ekf, 10)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.on_lpos,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        # raw Gazebo scan: only its SIM-TIME stamp is used (mission clock). Absent on the real drone.
        self.create_subscription(LaserScan, '/airmouse/scan', self.on_sim_scan, qos_profile_sensor_data)
        if self.avoid_topic:
            self.create_subscription(LaserScan, self.avoid_topic, self.on_scan_av, qos_profile_sensor_data)
        self.create_subscription(String, '/airmouse/survivors', self.on_survivors, 10)
        self.create_subscription(String, '/airmouse/camera_obstacles', self.on_cam_obstacles, 10)
        self.pub_cmd = self.create_publisher(Twist, '/airmouse/cmd_vel', 10)
        self.pub_state = self.create_publisher(String, '/airmouse/mission_state', 10)
        self.pub_grid = self.create_publisher(String, '/airmouse/grid', 10)
        self.pub_pose = self.create_publisher(String, '/airmouse/pose_belief', 10)
        self.pub_mk = self.create_publisher(MarkerArray, '/airmouse/grid_markers', 10)
        self.pub_origin = self.create_publisher(GeoPointStamped, '/mavros/global_position/set_gp_origin', 10)
        self.cli_mode = self.create_client(SetMode, '/mavros/set_mode')
        self.cli_arm = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.cli_tko = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.cli_rate = self.create_client(MessageInterval, '/mavros/set_message_interval')

        # sensors / FCU
        self.map = None
        self.map_seq = 0
        self.scan = None
        self.scan_seq = 0
        self.fcu = State()
        self.ekf_ok = 0
        self.z = None
        self.sim_t = None            # last Gazebo stamp (s) and the wall time it arrived
        self.sim_t_wall = 0.0
        self.rtf = 1.0
        # state machine
        self.state = 'WAIT_LINK'
        self.t_state = time.time()
        self.futures = {}
        self.retries = 0
        self.seen_armed = False
        # map <-> arena frame
        self.p0 = self.yaw0 = None   # map-frame pose at the pad (lock)
        self.corr = [0.0, 0.0, 0.0]  # grid alignment: rot, dx, dy (raw arena -> corrected arena)
        # exploration
        self.visited = set()
        self.cur = None              # cell we are in (last arrived)
        self.path = []               # cells still to fly through, path[0] = current target
        self.path_new = False        # last cell of the path is a first visit
        self.phase = 'DECIDE'        # DECIDE | MOVE | MEASURE | NUDGE | NUDGE_LOOK
        self.last_dir = (0, 1)
        self.obs = {}                # edge key -> list of close-range LiDAR results (WALL / OPEN)
        self.traversed = set()       # edge keys physically flown through -> OPEN
        self.blocked = set()         # edge keys we could not pass (safety_filter) -> WALL
        self.rechecked = set()       # edge keys already given a second, closer look
        self.retried_blocked = set() # blocked doorways given one more try in the final pass
        self.n_rechecks = 0
        self.stuck_count = {}
        self.best_d, self.t_progress = float('inf'), 0.0
        self.measure_from = 0
        self.nudge = None            # (direction, start time)
        self.pending_nudge = None    # (cell, direction, reason) — nudge once we get there
        self.votes, self.nudge_votes = {}, []
        self.returning = False
        self.n_new = self.n_known = 0
        self.dist = 0.0
        self.last_xy = None
        self.t_takeoff = self.t_explore = self.t_explore_end = self.t_land = None
        self.w_explore = None
        self.link_lost_at = None
        self.end_reason = None
        self.create_timer(0.1, self.tick)
        self.create_timer(2.0, self.publish_grid)
        self.create_timer(3.0, self.update_alignment)
        self.log(f'arena {self.W}x{self.H}, entry {self.entry}, pad {self.pad}, alt {self.alt} m')

    # ------------------------------------------------------------ callbacks
    def on_map(self, m):
        self.map = m
        self.map_seq += 1

    def on_scan(self, m):
        self.scan = m
        self.scan_seq += 1
        if self.grid_snap and self.p0 is not None and self.state in ('CLIMB', 'EXPLORE', 'LAND', 'LANDING'):
            try:
                self.update_snap()
            except Exception as e:                       # never let a fit problem stop the mission
                self.get_logger().warn(f'grid snap skipped: {e}', throttle_duration_sec=10.0)
        if self.state in ('EXPLORE', 'LAND', 'LANDING'):
            # near-touch monitor: something closer than the rotor reach = the props would touch it.
            # (The sim frame has no rotor collision shapes - they crashed Gazebo - so we count it here.)
            near = min((r for r in m.ranges if math.isfinite(r)), default=math.inf)
            self.closest = min(self.closest, near)
            if near < self.touch_dist and not self.in_touch:
                self.in_touch = True
                self.touches += 1
                self.log(f'NEAR-TOUCH #{self.touches}: something {near:.2f} m from the centre '
                         f'(rotor reach {self.touch_dist:.2f} m) at cell {self.cur}')
            elif near > self.touch_dist + 0.03:
                self.in_touch = False

    def on_scan_av(self, m):
        self.scan_av, self.scan_av_t = m, time.time()

    def on_survivors(self, m):
        try:
            d = json.loads(m.data)
            self.survivors, self.cam_frames = d.get('survivors', []), d.get('frames_used', 0)
            self.cam_cov = d.get('coverage', '')
        except ValueError:
            pass

    def on_cam_obstacles(self, m):
        try:
            self.cam_obstacles = json.loads(m.data).get('obstacles', [])
        except ValueError:
            pass

    def on_sim_scan(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        now = time.time()
        if self.sim_t is not None and now > self.sim_t_wall and t > self.sim_t:
            self.rtf = 0.8 * self.rtf + 0.2 * min(2.0, (t - self.sim_t) / (now - self.sim_t_wall))
        self.sim_t, self.sim_t_wall = t, now

    def on_state(self, m):
        self.fcu = m

    def on_ekf(self, m):
        self.ekf_ok = self.ekf_ok + 1 if m.data else 0

    def on_lpos(self, m):
        self.z = m.pose.position.z

    def now(self):
        """Mission clock: simulation time while Gazebo runs (= real-world time), else wall time."""
        w = time.time()
        if self.sim_t is not None:
            # never mix clocks: once the simulator clock is seen it is the only clock
            # (if Gazebo stops, simulated time stops too)
            return self.sim_t + min(w - self.sim_t_wall, 0.5) * self.rtf
        return w

    def log(self, s):
        self.get_logger().info(s)

    def set_state(self, s):
        self.log(f'STATE {self.state} -> {s}')
        self.state, self.t_state = s, time.time()
        self.pub_state.publish(String(data=s))

    def in_state_for(self):
        return time.time() - self.t_state

    # ------------------------------------------------------------ frames
    def map_pose(self, stamp=None):
        """SLAM pose (map frame). stamp: pose at that time (e.g. a scan's), falling back to the latest."""
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time() if stamp is None else Time.from_msg(stamp))
        except Exception:
            if stamp is not None:
                return self.map_pose()
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def raw_from_map(self, mx, my):
        dx, dy = rot(mx - self.p0[0], my - self.p0[1], self.psi_w - self.yaw0)
        return self.w0[0] + dx, self.w0[1] + dy

    def corrected(self, x, y):
        r, cx, cy = self.corr
        dx, dy = rot(x - self.w0[0], y - self.w0[1], r)
        return self.w0[0] + dx + cx, self.w0[1] + dy + cy

    def uncorrected(self, x, y):
        r, cx, cy = self.corr
        dx, dy = rot(x - cx - self.w0[0], y - cy - self.w0[1], -r)
        return self.w0[0] + dx, self.w0[1] + dy

    def world_pose(self, stamp=None):
        """Pose in the arena frame (x East, y North, cell (i,j) = [i,i+1]x[j,j+1]), grid-aligned."""
        mp = self.map_pose(stamp)
        if mp is None or self.p0 is None:
            return None
        x, y = self.corrected(*self.raw_from_map(mp[0], mp[1]))
        r, sx, sy = self.snap                        # local grid snap from the live scan (see update_snap)
        return x + sx, y + sy, gt.wrap(mp[2] + self.psi_w - self.yaw0 + self.corr[0] + r)

    def update_snap(self):
        """LOCAL GRID SNAP: arena walls lie on whole-metre lines. Place the live scan's points (within
        snap_radius of the drone) in the arena frame using the current belief, fit the small rotation + shift
        that puts them on grid lines (same fit as the map-wide one, pivot = the drone), and move the belief
        part of the way there. Run every scan, so SLAM drift is corrected while it is still a few cm and the
        +-0.5 m ambiguity of a 1 m grid is never reached. (Measured before this: 0.5 m raw SLAM error, 0.27 m
        after the global fit, far from the pad on the 15x15.)"""
        # WHEN: ONLY while hovering at a cell centre (new cell, corner of an A* route, before a doorway retry).
        #  * Every scan while moving: ran away +0.10 -> +0.47 m along-track (15x15, 2026-11-09 morning).
        #  * Cross-track only while moving (tried 2026-11-09 evening, with the pose at the scan's timestamp):
        #    locked onto the wrong grid line on a 6x6 — belief 0.7 m off within 4 s at a corner, 64 %. REVERTED.
        #  * Hover-only (82.7 % run) was not frequent enough on long A* routes through the BENT part of the
        #    SLAM map (walls 0.2-0.6 m off, ~4.5 deg local rotation; offsets.py) -> SETTLE hovers at corners.
        #  * WHY moving breaks it (found 2026-11-09 18:05, runaway -0.33 m at (0,0) in a "hover" phase that
        #    began while still decelerating): a scan is a little older than the pose it is placed with, so
        #    walls appear shifted along the motion -> the snap shifts the belief -> the hover controller flies
        #    the drone towards the "centre" -> that motion shifts the next scan the same way -> runaway.
        #    So a scan is used only when the drone is really STILL (SLAM pose speed < 5 cm/s, yaw rate low).
        mp = self.map_pose()
        prev, self._snap_prev = getattr(self, '_snap_prev', None), (self.now(), mp)
        if self.phase not in ('MEASURE', 'DECIDE', 'SETTLE', 'NUDGE_LOOK', 'MOVE', 'LOOK'):
            return
        if mp is None or prev is None or prev[1] is None:
            return
        dt = self._snap_prev[0] - prev[0]
        if not 0.0 < dt < 1.0:
            return
        if self.phase == 'MOVE':
            if self.track_walls and abs(gt.wrap(mp[2] - prev[1][2])) / dt < 0.15:
                self.track_side_walls()
            return
        if (math.hypot(mp[0] - prev[1][0], mp[1] - prev[1][1]) / dt > 0.05
                or abs(gt.wrap(mp[2] - prev[1][2])) / dt > 0.05):
            return
        sc = self.scan
        ranges = getattr(sc, 'ranges', None)
        if not ranges:
            return
        pose = self.world_pose()
        if pose is None:
            return
        turning = abs(gt.wrap(self.heading - pose[2])) >= 0.05      # a scan taken mid-turn is smeared
        import numpy as np
        r = np.asarray(ranges, dtype=float)
        ang = pose[2] + self.laser_yaw(sc.header.frame_id) + sc.angle_min + np.arange(len(r)) * sc.angle_increment
        keep = np.isfinite(r) & (r < self.snap_radius)
        if keep.sum() < 60:
            return
        xs, ys = pose[0] + r[keep] * np.cos(ang[keep]), pose[1] + r[keep] * np.sin(ang[keep])
        # search +-0.40 m (was 0.25): the fit already looks over the whole +-0.5 m of a 1 m grid; 0.25 threw away
        # real corrections — 78.7 % run, belief 0.31 m off at (2,8) for minutes, every fit rejected, home failed.
        # Only still-drone scans reach here, so the error is never near the 0.5 m ambiguity.
        f = gt.snap_fit(xs, ys, (pose[0], pose[1]), max_shift=0.40)
        if f is None:
            return
        rot, dx, dy = f
        k = self.snap_alpha
        if (dx is not None and abs(k * dx) > 0.04) or (dy is not None and abs(k * dy) > 0.04):
            self.get_logger().info(
                f'snap step: phase {self.phase} cell {self.cur} fit dx {dx if dx is None else round(dx, 3)} '
                f'dy {dy if dy is None else round(dy, 3)} rot {math.degrees(rot):+.2f} deg, '
                f'{int(keep.sum())} pts, snap now ({self.snap[1]:+.2f},{self.snap[2]:+.2f})',
                throttle_duration_sec=0.5)
        # heading: only while not turning, gently. Limit 20 deg (4 deg, then 7 deg saturated on the 15x15:
        # the SLAM heading itself drifts by that much over a 500 m flight).
        if not turning:
            self.snap[0] = max(-0.35, min(0.35, self.snap[0] + 0.1 * rot))
        # +-0.35 m saturated on the 82.7 % run (the drone then really was 0.35+ m off); each hover fit searches
        # only +-0.25 m around the current belief, so a larger total does not mean larger jumps.
        # +-0.6 m also saturated (78.7 % run: needed ~1.05 m near (14,6), truth logger); the limit is not what keeps
        # this safe (the stillness gate and the per-fit search are), so allow the full SLAM bend.
        lim = 1.2
        if dx is not None:                               # only directions the walls actually pin down
            self.snap[1] = max(-lim, min(lim, self.snap[1] + k * dx))
        if dy is not None:
            self.snap[2] = max(-lim, min(lim, self.snap[2] + k * dy))
        self.snap_fits += 1
        big = math.hypot(self.snap[1] - self._snap_logged[1], self.snap[2] - self._snap_logged[2])
        if big > 0.1:
            self._snap_logged = list(self.snap)
            self.log(f'grid snap: position corrected by ({self.snap[1]:+.2f}, {self.snap[2]:+.2f}) m, '
                     f'yaw {math.degrees(self.snap[0]):+.1f} deg (LiDAR walls vs 1 m grid)')

    def side_wall(self, pose, axis, lat):
        """A straight wall running ALONG `axis` on the `lat` side of the drone, seen in the live scan:
        (distance, angle of the wall relative to axis) or None. It must be a real wall - a straight line of
        returns at least 0.7 m long passing the drone on that side, with nothing in front of it - so a pillar,
        a doorway in the side wall or an obstacle never counts."""
        pts = []
        for px, py in self.scan_points(pose):
            al = px * axis[0] + py * axis[1]
            l = px * lat[0] + py * lat[1]
            if abs(al) < 0.6 and 0.15 < l < 0.9:
                pts.append((al, l))
        mid = sorted(l for al, l in pts if abs(al) < 0.15)
        if len(mid) < 3:
            return None
        a, b = mid[len(mid) // 2], 0.0
        inl = []
        for tol in (0.12, 0.04):                         # line l = a + b*al: rough, then tight
            inl = [(al, l) for al, l in pts if abs(l - a - b * al) < tol]
            n = len(inl)
            if n < 12:
                return None
            sa = sum(al for al, _ in inl) / n
            sl = sum(l for _, l in inl) / n
            var = sum((al - sa) ** 2 for al, _ in inl)
            if var < 1e-6:
                return None
            b = sum((al - sa) * (l - sl) for al, l in inl) / var
            a = sl - b * sa
        als = [al for al, _ in inl]
        if min(als) > -0.35 or max(als) < 0.35 or abs(b) > 0.25:
            return None                                  # too short (doorway / pillar) or not along the axis
        if any(l < a + b * al - 0.08 for al, l in pts):
            return None                                  # something stands in front of the wall
        return a, math.atan(b)

    def track_side_walls(self):
        """WHILE MOVING along a corridor: correct the CROSS-track position and the heading of the belief from
        the side walls. The drone already steers on those walls (wall_centering), so it stays centred while the
        belief (SLAM pose + snap) silently drifts sideways - 3-12 cm per metre in the far half of the 15x15 -
        and after a long A* leg with no hover the belief was a whole cell off (run 2026-11-10 12:16: believed
        (10,9), really in (10,10), 78.2 %). Distance to a wall beside the drone does not depend on WHEN the
        position was sampled (motion is along the wall), so unlike the full grid fit this is safe while moving."""
        if not self.path or self.path[0] == self.cur or self.dodging:
            return
        pose = self.world_pose()
        if pose is None or abs(gt.wrap(self.heading - pose[2])) > 0.12:
            return
        ax = self.last_dir
        lat = (-ax[1], ax[0])
        left = self.side_wall(pose, ax, lat)
        right = self.side_wall(pose, ax, (-lat[0], -lat[1]))
        if left is None and right is None:
            return
        # where the drone really is across the corridor (+ = towards lat), from the wall distance(s)
        if left and right:
            off, slope = (right[0] - left[0]) / 2.0, (left[1] - right[1]) / 2.0
        elif left:
            off, slope = self.face - left[0], left[1]
        else:
            off, slope = right[0] - self.face, -right[1]
        q = (pose[0] - self.cur[0] - 0.5) * lat[0] + (pose[1] - self.cur[1] - 0.5) * lat[1]   # where it believes
        res = off - q
        if abs(res) > 0.35:
            # more than a third of a cell: that wall may belong to the next corridor - leave it to a hover fit
            self.n_track_rej += 1
            self.get_logger().info(f'side walls disagree with the position by {res:+.2f} m at {self.cur} '
                                   f'(moving) - not applied', throttle_duration_sec=2.0)
            return
        g = self.track_gain
        self.snap[1] = max(-1.2, min(1.2, self.snap[1] + g * res * lat[0]))
        self.snap[2] = max(-1.2, min(1.2, self.snap[2] + g * res * lat[1]))
        # a wall that looks rotated by +slope means the believed heading is too large by slope
        self.snap[0] = max(-0.35, min(0.35, self.snap[0] - 0.5 * g * slope))
        self.n_track += 1

    def world_to_map(self, x, y):
        rx, ry = self.uncorrected(x, y)
        dx, dy = rot(rx - self.w0[0], ry - self.w0[1], self.yaw0 - self.psi_w)
        return self.p0[0] + dx, self.p0[1] + dy

    def lookup(self, x, y):
        """Occupancy value at an arena-frame point."""
        m = self.map
        if m is None:
            return None
        mx, my = self.world_to_map(x, y)
        r = m.info.resolution
        ix = int(math.floor((mx - m.info.origin.position.x) / r))
        iy = int(math.floor((my - m.info.origin.position.y) / r))
        if 0 <= ix < m.info.width and 0 <= iy < m.info.height:
            return m.data[iy * m.info.width + ix]
        return None

    def update_alignment(self):
        """Fit the 1 m grid to the walls in the SLAM map (small rotation + shift), smoothed."""
        if not self.align_grid or self.map is None or self.p0 is None:
            return
        try:
            import numpy as np
        except ImportError:
            return
        m = self.map
        d = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        iy, ix = np.nonzero(d >= 65)
        if len(ix) < 150:
            return
        r = m.info.resolution
        mx = m.info.origin.position.x + (ix + 0.5) * r
        my = m.info.origin.position.y + (iy + 0.5) * r
        c, s = math.cos(self.psi_w - self.yaw0), math.sin(self.psi_w - self.yaw0)
        x = self.w0[0] + c * (mx - self.p0[0]) - s * (my - self.p0[1])
        y = self.w0[1] + s * (mx - self.p0[0]) + c * (my - self.p0[1])
        keep = (x > -0.3) & (x < self.W + 0.3) & (y > -0.3) & (y < self.H + 0.3)
        f = gt.fit_grid(x[keep], y[keep], self.w0)
        if f is None:
            return
        old = list(self.corr)
        self.corr = [0.5 * o + 0.5 * n for o, n in zip(self.corr, f[:3])]
        if abs(self.corr[0] - old[0]) > math.radians(0.3) or math.hypot(self.corr[1] - old[1],
                                                                          self.corr[2] - old[2]) > 0.03:
            self.log(f'grid aligned to map: rot {math.degrees(self.corr[0]):+.2f} deg, '
                     f'shift ({self.corr[1]:+.2f}, {self.corr[2]:+.2f}) m')

    # ------------------------------------------------------------ edge beliefs
    def in_arena(self, c):
        return 0 <= c[0] < self.W and 0 <= c[1] < self.H

    def edge_state(self, a, b, final=False):
        if {a, b} == {self.pad, self.entry}:
            return gt.OPEN                           # the entry opening is known
        if not (self.in_arena(a) and self.in_arena(b)):
            return gt.WALL                           # never leave the arena (perimeter is enclosed)
        k = ekey(a, b)
        o = self.obs.get(k)
        if k in self.blocked:
            # could not fly through. For navigation that is a wall; for the reported map the
            # LiDAR looks decide (a tight corner can block the drone without being a wall)
            if not (final and o and o.count(gt.OPEN) > o.count(gt.WALL)):
                return gt.WALL
        if k in self.traversed:
            return gt.OPEN
        if o:
            nw, no = o.count(gt.WALL), o.count(gt.OPEN)
            if nw != no:
                return gt.WALL if nw > no else gt.OPEN
            # tie: in flight -> UNKNOWN (triggers a closer look); in the final report -> latest look
            return o[-1] if final else gt.UNKNOWN
        return gt.classify_edge(self.lookup, a, b, force=final)

    def report_edge(self, a, b, final):
        """Edge state for the map we report (inside edges = beliefs; perimeter handled separately)."""
        if self.in_arena(a) and self.in_arena(b):
            return self.edge_state(a, b, final)
        if {a, b} == {self.pad, self.entry}:
            return gt.OPEN                           # the entrance
        if self.perimeter_walls:
            return gt.WALL                           # NIDAR arena is enclosed except the entrance
        o = self.obs.get(ekey(a, b))
        if o:
            nw, no = o.count(gt.WALL), o.count(gt.OPEN)
            return (gt.WALL if nw > no else gt.OPEN) if nw != no else o[-1]
        return gt.classify_edge(self.lookup, a, b, force=final)

    def belief_walls(self, final=False):
        walls = gt.empty_walls(self.W, self.H)
        for j in range(self.H + 1):
            for i in range(self.W):
                walls['h'][j][i] = self.report_edge((i, j - 1), (i, j), final)
        for j in range(self.H):
            for i in range(self.W + 1):
                walls['v'][j][i] = self.report_edge((i - 1, j), (i, j), final)
        return walls

    def ray_range(self, d, pose, half_deg=None):
        """Median LiDAR range in world direction d (unit vector), within +-half_deg. None if no data.
        Nothing within range counts as far (99 m)."""
        sc = self.scan
        ranges = getattr(sc, 'ranges', None)
        if not ranges or pose is None:
            return None
        phi = math.atan2(d[1], d[0])
        beta = gt.wrap(phi - pose[2] - self.laser_yaw(sc.header.frame_id))   # direction in the laser frame
        half = math.radians(self.ray_half_deg if half_deg is None else half_deg)
        rs = []
        for k, r in enumerate(ranges):
            ang = gt.wrap(sc.angle_min + k * sc.angle_increment - beta)
            if abs(ang) <= half:
                if math.isinf(r):
                    rs.append(99.0)
                elif not math.isnan(r):
                    rs.append(r)
        if len(rs) < 3:
            return None
        rs.sort()
        return rs[len(rs) // 2]

    def wall_centering(self, pose, lat):
        """Sideways correction (m, along unit vector lat) that puts the drone midway between the side walls,
        measured directly with the LiDAR. Arena walls sit on the 1 m grid lines, so seen from a cell's centre
        line a side wall face is 0.5 - thickness/2 away (self.face). Only walls closer than 0.85 m count (a
        farther reading is an opening or a room). None = no side wall to centre on -> use the map position."""
        dl = self.ray_range(lat, pose, 10.0)
        dr = self.ray_range((-lat[0], -lat[1]), pose, 10.0)
        wl = dl is not None and dl < 0.85
        wr = dr is not None and dr < 0.85
        if wl and wr:
            c = (dl - dr) / 2.0
        elif wl:
            c = dl - self.face
        elif wr:
            c = self.face - dr
        else:
            return None
        return max(-0.3, min(0.3, c))

    def scan_points(self, pose, avoid=False):
        """Current scan as world-frame vectors from the drone (cached per scan).
        avoid=True: the scan with the camera's low obstacles in it, if that node is running and fresh."""
        if avoid and self.scan_av is not None and time.time() - self.scan_av_t < 1.0:
            sc = self.scan_av
            base = pose[2] + self.laser_yaw(sc.header.frame_id)
            return [(r * math.cos(base + sc.angle_min + k * sc.angle_increment),
                     r * math.sin(base + sc.angle_min + k * sc.angle_increment))
                    for k, r in enumerate(sc.ranges) if math.isfinite(r)]
        if getattr(self, '_pts_seq', -1) == self.scan_seq:
            return self._pts
        sc = self.scan
        pts = []
        ranges = getattr(sc, 'ranges', None)
        if ranges:
            base = pose[2] + self.laser_yaw(sc.header.frame_id)
            for k, r in enumerate(ranges):
                if math.isfinite(r):
                    a = base + sc.angle_min + k * sc.angle_increment
                    pts.append((r * math.cos(a), r * math.sin(a)))
        self._pts, self._pts_seq = pts, self.scan_seq
        return pts

    def gap_offset(self, pose, axis, lat, ahead, want):
        """SLIDING WINDOW: is the strip ahead (drone width + margin) clear if we shift sideways by o?
        Offsets o (m, along lat, relative to where the drone is now) from -max to +max in 5 cm steps; the
        strip runs from just behind the drone (so we never slide into something beside us) to `ahead`.
          None      -> the strip at the wanted offset `want` is clear: green, fly normally
          float o   -> obstacle: slide to o (the clear offset closest to `want`)
          'blocked' -> no clear strip: stop (the stuck watchdog then re-plans)"""
        hw, omax = self.gap_half_width, self.gap_max_offset
        rel, pairs = [], []
        for px, py in self.scan_points(pose, avoid=True):
            al = px * axis[0] + py * axis[1]
            if -hw < al < ahead:
                l = px * lat[0] + py * lat[1]
                rel.append(l)
                pairs.append((al, l))

        def free(o):
            return all(abs(l - o) >= hw for l in rel)

        if free(want):
            return None
        # A wall ACROSS the whole strip is the end of the corridor (the target cell's far wall seen a bit early
        # because the forward position is a few cm off), not an obstacle: stop the strip just before it.
        # An obstacle (pillar, box) covers only part of the strip's width.
        block = sorted((al, l) for al, l in pairs if abs(l - want) < hw)
        if block:
            near = block[0][0]
            band = [l for al, l in block if al < near + 0.12]
            if band and max(band) - min(band) > 1.5 * hw:          # spans the strip's width
                rel = [l for (al, l) in pairs if al < near - 0.05]
                if free(want):
                    return None
        # remember what blocked the wanted line (for the log)
        bad = min(pairs, key=lambda p: abs(p[1] - want))
        self.gap_diag = f'nearest point in the strip: {bad[0]:+.2f} m ahead, {bad[1]:+.2f} m sideways ' \
                        f'(wanted line {want:+.2f} m, look-ahead {ahead:.2f} m)'
        n = int(round(omax / 0.05))
        cands = sorted((k * 0.05 for k in range(-n, n + 1)), key=lambda o: abs(o - want))
        for o in cands:
            if free(o):
                return o
        return 'blocked'

    def ray_check(self, cell, d, pose):
        """Close-range LiDAR look from the drone at the edge of `cell` in world direction d.
        THREE rays, aimed at the middle of the edge and 0.2 m either side of it along the edge line. A wall
        blocks all three; a pillar/obstacle standing in a doorway blocks only one, so it is not mistaken
        for a wall (2 of 3 decide)."""
        if pose is None:
            return gt.UNKNOWN
        ex, ey = cell[0] + 0.5 + 0.5 * d[0], cell[1] + 0.5 + 0.5 * d[1]
        t = (-d[1], d[0])
        nw = no = 0
        for s in (-0.2, 0.0, 0.2):
            vx, vy = ex + s * t[0] - pose[0], ey + s * t[1] - pose[1]
            dist = math.hypot(vx, vy)
            if dist < 0.15:
                continue
            r = self.ray_range((vx / dist, vy / dist), pose, 4.0)
            if r is None:
                continue
            if r < dist + 0.15:
                nw += 1
            elif r > dist + 0.45:
                # "nothing there" is only trustworthy if the edge is outside the LiDAR's blind zone
                # (returns closer than ~0.30 m are dropped and look exactly like an opening)
                if r < 50 or dist > 0.40:
                    no += 1
        if nw >= 2:
            return gt.WALL
        if no >= 2:
            return gt.OPEN
        return gt.UNKNOWN

    def laser_yaw(self, frame):
        """Mounting yaw of the LiDAR on the body (static TF base_link -> laser frame), cached.
        0 in the sim; on the real drone it comes from the measured static TF, so a rotated RPLIDAR
        mount is handled in one place (the same TF slam_toolbox uses)."""
        cache = getattr(self, '_laser_yaw', None)
        if cache is not None and cache[0] == frame:
            return cache[1]
        try:
            t = self.tf.lookup_transform('base_link', frame, Time())
            q = t.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self._laser_yaw = (frame, yaw)
            if abs(yaw) > 0.01:
                self.log(f'LiDAR mounted at {math.degrees(yaw):+.1f} deg yaw (from TF)')
            return yaw
        except Exception:
            return 0.0

    def measure_cell(self, cell, pose, votes):
        """Record the close-range look at all 4 edges of `cell` (majority over several scans)."""
        out = {}
        for d in ((0, 1), (1, 0), (0, -1), (-1, 0)):
            nb = (cell[0] + d[0], cell[1] + d[1])
            v = [x for x in votes.get(d, []) if x != gt.UNKNOWN]
            if not v:
                out[d] = gt.UNKNOWN
                continue
            st = gt.WALL if v.count(gt.WALL) > v.count(gt.OPEN) else gt.OPEN
            if v.count(gt.WALL) == v.count(gt.OPEN):
                st = gt.UNKNOWN
            out[d] = st
            if st != gt.UNKNOWN:
                self.obs.setdefault(ekey(cell, nb), []).append(st)
        return out

    # ------------------------------------------------------------ service helpers
    def call(self, tag, client, req):
        if not client.service_is_ready():
            return False
        self.futures[tag] = client.call_async(req)
        return True

    def result(self, tag):
        f = self.futures.get(tag)
        if f is not None and f.done():
            del self.futures[tag]
            return f.result()
        return None

    def set_mode(self, mode):
        return self.call('mode', self.cli_mode, SetMode.Request(custom_mode=mode))

    # ------------------------------------------------------------ main loop
    def tick(self):
        s = self.state
        if s == 'WAIT_LINK':
            if self.fcu.connected:
                # Position + attitude from the FC at 30 Hz. At the default (4-5 Hz) the position reached us in
                # 10 cm steps at 0.5 m/s. In SITL the rates also come from MAV1_* in gps_denied_flow.parm;
                # this request covers a real FC whose stream rates were left at the defaults.
                if self.cli_rate.service_is_ready():
                    for mid in (32, 30):                 # LOCAL_POSITION_NED, ATTITUDE
                        self.cli_rate.call_async(MessageInterval.Request(message_id=mid, message_rate=30.0))
                self.set_state('WAIT_EKF')
        elif s == 'WAIT_EKF':
            if self.ekf_ok >= 5:
                self.set_state('WAIT_SLAM')
            elif self.in_state_for() > 15 and int(self.in_state_for()) % 15 == 0:
                self.get_logger().info('still waiting for /airmouse/ekf_ready (flow + rangefinder)...',
                                       throttle_duration_sec=14.0)
        elif s == 'WAIT_SLAM':
            mp = self.map_pose()
            if mp is not None and self.map is not None:
                self.p0, self.yaw0 = (mp[0], mp[1]), mp[2]
                self.log(f'grid locked: pad {self.pad} = map ({mp[0]:.2f},{mp[1]:.2f}) yaw {math.degrees(mp[2]):.1f} deg')
                self.visited, self.cur = {self.pad}, self.pad
                self.publish_origin()
                self.set_state('GUIDED')
        elif s == 'GUIDED':
            if self.fcu.mode == 'GUIDED':
                self.retries = 0
                self.set_state('ARM_TAKEOFF')
            elif 'mode' not in self.futures and self.in_state_for() > 2.0:
                self.set_mode('GUIDED')
                self.mode_tries = getattr(self, 'mode_tries', 0) + 1
                if self.mode_tries % 5 == 0:
                    self.log(f'GUIDED refused {self.mode_tries}x (mode still {self.fcu.mode}) — '
                             'ArduPilot needs a position estimate: check rangefinder/flow in the FCU messages')
                self.t_state = time.time()
        elif s == 'ARM_TAKEOFF':
            self.do_arm_takeoff()
        elif s == 'CLIMB':
            if self.fcu.armed:
                self.seen_armed = True
            if self.z is not None and self.z >= 0.85 * self.alt:
                self.log(f'airborne at {self.z:.2f} m (EKF height from rangefinder)')
                self.t_explore, self.w_explore = self.now(), time.time()
                self.phase = 'DECIDE'
                self.set_state('EXPLORE')
            # /mavros/state follows the FCU's 1 Hz heartbeat in SIM time (~3 s wall at 0.35x):
            # only a disarm AFTER we have seen "armed" counts as a failure.
            elif (self.seen_armed and not self.fcu.armed) or self.in_state_for() > 60:
                self.log(f'takeoff failed ({"disarmed" if not self.fcu.armed else "no climb in 60 s"}) -> LAND')
                self.set_state('LAND')
        elif s == 'EXPLORE':
            if not self.fcu.connected:
                # MAVROS lost the FCU heartbeat: /mavros/state then also reads "not armed". That is NOT
                # a disarm. Stop commanding (the FC holds position on its own) and wait for the link.
                if self.link_lost_at is None:
                    self.link_lost_at = time.time()
                    self.log('FCU LINK LOST (no heartbeat) — not commanding, waiting for it to come back')
                elif time.time() - self.link_lost_at > 30.0:
                    self.end_reason = 'flight-controller link lost for 30 s (in simulation: Gazebo/SITL stopped)'
                    self.log(self.end_reason + ' -> saving results')
                    self.set_state('DONE')
                return
            if self.link_lost_at is not None:
                self.log(f'FCU link back after {time.time() - self.link_lost_at:.0f} s')
                self.link_lost_at = None
                self.t_state = time.time()
            if not self.fcu.armed and self.in_state_for() > 10:
                self.end_reason = 'flight controller disarmed during exploration'
                self.log('disarmed during exploration!')
                self.set_state('DONE')
                return
            self.track_distance()
            self.explore_step()
        elif s == 'LAND':
            self.pub_cmd.publish(Twist())
            if 'mode' not in self.futures:
                self.set_mode('LAND')
                self.set_state('LANDING')
        elif s == 'LANDING':
            self.track_distance()
            if not self.fcu.armed and self.in_state_for() > 2:
                self.t_land = self.now()
                self.set_state('DONE')
            elif self.fcu.mode != 'LAND' and self.in_state_for() > 3 and 'mode' not in self.futures:
                self.set_mode('LAND')
        elif s == 'DONE':
            self.finish()
            self.set_state('FINISHED')
        self.result('mode')

    def publish_origin(self):
        g = GeoPointStamped()
        g.header.stamp = self.get_clock().now().to_msg()
        g.position.latitude, g.position.longitude, g.position.altitude = -35.363262, 149.165237, 584.0
        for _ in range(3):
            self.pub_origin.publish(g)

    def do_arm_takeoff(self):
        r = self.result('arm')
        if r is not None:
            if r.success:
                # takeoff IMMEDIATELY after arming (ArduPilot auto-disarms after DISARM_DELAY)
                self.call('tko', self.cli_tko, CommandTOL.Request(altitude=float(self.alt)))
                self.t_takeoff = self.now()
                self.log('armed -> takeoff sent')
            else:
                self.retries += 1
                self.log(f'arming refused (try {self.retries}) — pre-arm checks not passing yet')
                if self.retries > 30:      # SITL "Accels inconsistent" can last ~1 min on slow WSL sims
                    self.log('giving up arming')
                    self.set_state('DONE')
                self.t_state = time.time()
            return
        t = self.result('tko')
        if t is not None:
            if t.success:
                self.set_state('CLIMB')
            else:
                self.log(f'takeoff rejected (result {t.result}) -> LAND')
                self.set_state('LAND')
            return
        if not self.futures.get('arm') and not self.futures.get('tko') and self.in_state_for() > 3.0:
            self.call('arm', self.cli_arm, CommandBool.Request(value=True))
            self.t_state = time.time()

    def track_distance(self):
        p = self.world_pose()
        if p is None:
            return
        if self.last_xy is not None:
            step = math.hypot(p[0] - self.last_xy[0], p[1] - self.last_xy[1])
            if step < 0.5:                           # ignore map corrections / jumps
                self.dist += step
        self.last_xy = (p[0], p[1])

    # ------------------------------------------------------------ exploration
    def explore_step(self):
        if (self.max_explore_s > 0 and not self.returning
                and self.now() - self.t_explore > self.max_explore_s):
            self.log('flight-time budget reached -> A* home')
            self.go_home()
        pose = self.world_pose()
        if pose is None:
            self.pub_cmd.publish(Twist())
            return
        # position belief for the GCS / the sim cross-check tool (tools/pose_truth.py)
        self.pub_pose.publish(String(data=json.dumps(
            {'pose': pose, 'snap': self.snap, 'phase': self.phase, 'cell': self.cur, 'state': self.state})))
        if self.phase == 'DECIDE':
            self.hold(pose)
            self.decide(pose)
        elif self.phase == 'MEASURE':
            self.hold(pose)
            if self.scan_seq - self.measure_from >= self.measure_scans:
                self.finish_measure(pose)
            else:
                d = (self.scan_seq - self.measure_from) - 1
                if 0 <= d and self.scan is not None and getattr(self, '_last_vote_seq', -1) != self.scan_seq:
                    self._last_vote_seq = self.scan_seq
                    for dd in ((0, 1), (1, 0), (0, -1), (-1, 0)):
                        self.votes.setdefault(dd, []).append(self.ray_check(self.cur, dd, pose))
        elif self.phase in ('NUDGE', 'NUDGE_LOOK'):
            self.nudge_step(pose)
        elif self.phase == 'SETTLE':
            # short hover at a cell centre so the grid snap can fix the ALONG-track position too
            self.hold(pose)
            # until 3 corrections from a STILL drone were applied (at least settle_s, at most 3x settle_s)
            el = self.now() - self.settle_t0
            if el >= self.settle_s and (self.snap_fits - self.settle_fits0 >= 3 or el >= 3 * self.settle_s):
                self.phase = 'MOVE'
                self.begin_leg()
        elif self.phase == 'LOOK':
            # camera look at the next cell before entering it: turn on the spot, then hover look_s facing it
            self.hold(pose)
            now = self.now()
            if abs(gt.wrap(self.heading - pose[2])) < 0.15:
                if self.look_ok_t is None:
                    self.look_ok_t = now
            if (self.look_ok_t is not None and now - self.look_ok_t >= self.look_s) or now - self.look_t0 > 14.0:
                self.phase = self.look_next
                self.best_d, self.t_progress = float('inf'), now
        elif self.phase == 'MOVE':
            self.move_step(pose)

    def hold(self, pose):
        """Hover at the centre of the current cell, heading held."""
        self.fly_to(pose, self.cur[0] + 0.5, self.cur[1] + 0.5, 0.3, axis=None)

    def fly_to(self, pose, tx, ty, vmax, axis, center=True):
        ex, ey = tx - pose[0], ty - pose[1]
        if axis is None:
            if center and self.lidar_centering and math.hypot(ex, ey) < 0.4:
                # holding near a cell centre: centre between the walls in x and y where there are walls
                cx = self.wall_centering(pose, (1.0, 0.0))
                cy = self.wall_centering(pose, (0.0, 1.0))
                ex = ex if cx is None else cx
                ey = ey if cy is None else cy
            vx, vy = 0.9 * ex, 0.9 * ey
            n = math.hypot(vx, vy)
            if n > vmax:
                vx, vy = vx * vmax / n, vy * vmax / n
        else:
            # axis-aligned move: along-track speed, hold the corridor centre line hard
            ax, ay = axis
            along = ex * ax + ey * ay
            cross_x, cross_y = ex - along * ax, ey - along * ay
            lat = (-ay, ax)
            if self.lidar_centering:
                # centre on the actual side walls (LiDAR) rather than on the map estimate: the map is good
                # to 5-20 cm, the walls are what we must not touch
                c = self.wall_centering(pose, lat)
                if c is not None:
                    cross_x, cross_y = c * lat[0], c * lat[1]
            blocked_ahead = False
            if self.avoid_obstacles and getattr(self.scan, 'ranges', None):
                # sliding window: keep a drone-wide strip ahead clear, slide sideways around obstacles
                want = cross_x * lat[0] + cross_y * lat[1]
                # look ahead only to just past the target centre: the target cell's far wall is ~0.49 m beyond
                # it and must never count as "in the way" (a 0.6 m minimum did exactly that near arrival:
                # false holds / slides / blocked doorways, 15x15 run 2026-11-08 14:41)
                g = self.gap_offset(pose, axis, lat, min(1.2, max(0.0, along) + 0.25), want)
                if g == 'blocked':
                    blocked_ahead = True
                    if not self.dodging:
                        self.log('obstacle ahead and no clear strip either side -> holding (watchdog re-plans); '
                                 + getattr(self, 'gap_diag', ''))
                        self.dodging = True
                elif g is not None:
                    cross_x, cross_y = g * lat[0], g * lat[1]
                    if not self.dodging and abs(g) > 0.1:
                        self.log(f'obstacle ahead -> sliding {abs(g):.2f} m {"left" if g > 0 else "right"} '
                                 f'(clear strip found); {getattr(self, "gap_diag", "")}')
                        self.dodging = True
                elif self.dodging:
                    self.log('strip ahead clear again -> back to the centre line')
                    self.dodging = False
            cross = math.hypot(cross_x, cross_y)
            v_along = max(-vmax, min(vmax, 0.9 * along))
            if abs(v_along) < 0.08 and abs(along) > self.tol:
                v_along = math.copysign(0.08, along)
            if cross > 0.12 or blocked_ahead:
                v_along = 0.0                       # well off the line (or nothing clear ahead): slide first
            elif cross > 0.08:
                v_along *= 0.3                      # re-centre, then speed up
            k = min(0.25, 1.5 * cross) / cross if cross > 1e-3 else 0.0
            vx, vy = v_along * ax + k * cross_x, v_along * ay + k * cross_y
        bx, by = rot(vx, vy, -pose[2])                        # world -> body (x fwd, y left)
        cmd = Twist()
        cmd.linear.x, cmd.linear.y = bx, by
        if self.z is not None:
            cmd.linear.z = max(-0.2, min(0.2, 0.8 * (self.alt - self.z)))
        # heading: the start heading, or the direction of travel (face_travel) — turned WHILE moving
        #   (a LOOK turns on the spot with a stiffer gain: full rate until ~9 deg are left)
        kyaw = 2.5 if self.phase == 'LOOK' else 1.0
        cmd.angular.z = max(-self.yaw_rate, min(self.yaw_rate, kyaw * gt.wrap(self.heading - pose[2])))
        self.pub_cmd.publish(cmd)
        return math.hypot(ex, ey)

    # ---- moving along a path
    def start_path(self, path, new):
        """path = cells to fly through (not including the current cell)."""
        self.path, self.path_new = list(path), new
        self.phase = 'MOVE'
        self.begin_leg()

    def begin_leg(self):
        t = self.path[0]
        self.last_dir = (t[0] - self.cur[0], t[1] - self.cur[1]) if t != self.cur else self.last_dir
        self.best_d, self.t_progress = float('inf'), self.now()
        # camera heading: face the cell we are about to enter
        #   'new' = only when entering a NEW cell (unseen area, where survivors can be) — default
        #   'all' = every move (measured: +16-29 min on a 15x15, not worth it); 'off' = keep start heading
        if t != self.cur and (self.face_travel == 'all' or
                              (self.face_travel == 'new' and self.path_new and len(self.path) == 1)):
            self.heading = math.atan2(self.last_dir[1], self.last_dir[0])
            if (self.look_first and self.path_new and len(self.path) == 1 and t not in self.looked
                    and self.in_arena(t) and self.floor_seen(t) < self.look_cov):
                self.looked.add(t)
                self.n_looks += 1
                self.phase, self.look_t0, self.look_ok_t, self.look_next = 'LOOK', self.now(), None, 'MOVE'

    def room_look(self):
        """From the current cell: a diagonal neighbour across an open 2x2 block (a room) whose floor the camera
        has not seen well yet -> turn to it and look (phase LOOK), then decide again. True if a look started."""
        cur = self.cur
        if not self.in_arena(cur):
            return False
        for dx, dy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            q = (cur[0] + dx, cur[1] + dy)
            if q in self.looked_diag or not self.in_arena(q) or self.floor_seen(q) >= self.room_cov:
                continue
            a, b = (q[0], cur[1]), (cur[0], q[1])
            e1, e2 = self.edge_state(cur, a), self.edge_state(cur, b)
            e3, e4 = self.edge_state(a, q), self.edge_state(b, q)
            # one way round the block known open, the other not known to be walled
            if not ((e1 == gt.OPEN and e3 == gt.OPEN and gt.WALL not in (e2, e4))
                    or (e2 == gt.OPEN and e4 == gt.OPEN and gt.WALL not in (e1, e3))):
                continue
            self.looked_diag.add(q)
            self.n_room_looks += 1
            self.heading = math.atan2(dy, dx)
            self.log(f'camera look across the room at {q} ({int(self.floor_seen(q) * 100)} % of its floor seen so far)')
            self.phase, self.look_t0, self.look_ok_t, self.look_next = 'LOOK', self.now(), None, 'DECIDE'
            return True
        return False

    def floor_seen(self, c):
        """Share of cell c's floor the camera has seen so far (survivor detector's coverage map); 1.0 if the
        detector is not running (no coverage data) so that nothing waits for it."""
        k = c[1] * self.W + c[0]
        if len(self.cam_cov) != self.W * self.H or not (0 <= k < len(self.cam_cov)):
            return 1.0
        return int(self.cam_cov[k]) / 10.0

    def move_step(self, pose):
        t = self.path[0]
        first_visit = self.path_new and len(self.path) == 1
        vmax = self.v_new if first_visit else self.v_known
        ld = self.last_dir
        al = (t[0] + 0.5 - pose[0]) * ld[0] + (t[1] + 0.5 - pose[1]) * ld[1]
        if t != self.cur:
            axis = ld
        else:
            # back to the centre of the current cell (after a failed try): if we are well off it ALONG the
            # travel axis (pushed through a doorway by a slide), come back sideways first, then along the axis.
            # A straight line from there cut the door post (15x15 camera run 2026-11-10 20:22).
            axis = None if abs(al) < 0.35 else (ld if al > 0 else (-ld[0], -ld[1]))
        d = self.fly_to(pose, t[0] + 0.5, t[1] + 0.5, vmax, axis)
        tol = self.tol if len(self.path) == 1 else 0.25          # pass through intermediate cells
        if d < tol:
            self.arrive_cell(t)
            return
        # Level with the target centre but held off it sideways by an obstacle (sliding window): that IS the
        # arrival. Waiting for the centre itself never ends when the obstacle stands on or just behind it — the
        # watchdog then "re-centred" through a doorway and the cell bookkeeping came apart (same run).
        if t != self.cur and self.dodging and abs(al) < tol:
            side = abs((t[0] + 0.5 - pose[0]) * -ld[1] + (t[1] + 0.5 - pose[1]) * ld[0])
            if side < self.gap_max_offset + 0.08:
                self.n_side_arrivals += 1
                self.log(f'at {t} beside an obstacle ({side:.2f} m off the centre line) - counted as arrived')
                self.dodging = False
                self.arrive_cell(t)
                return
        # Physically there already? A wall straight across our path at the target's far edge distance means
        # we ARE at the target centre, whatever the position estimate says (it lags along-track). Without
        # this the drone pushed against that wall until the watchdog gave up the doorway (82.7 % run).
        if t != self.cur and (len(self.path) == 1 or self.is_corner()):
            ax = self.last_dir
            along = (t[0] + 0.5 - pose[0]) * ax[0] + (t[1] + 0.5 - pose[1]) * ax[1]
            w = self.wall_ahead(pose, ax)
            # Only when the estimate ALREADY puts us well inside the target (< 0.25 m to go). At 0.3-0.5 m to go
            # the same wall could be the doorway itself, still closed in front of us: 15x15 run 78.7 % (2026-11-09
            # 19:32) accepted (14,5) at 0.43 m to go while really in (14,6) (belief 0.45 m ahead, truth logger),
            # mapped (14,5)-(14,6) OPEN and (14,4)-(14,5) WALL — both wrong — and sealed off 51 cells.
            # Ambiguous -> hover once (the grid snap settles which it is), then fly the leg again.
            if w is not None and w < self.face + 0.06:
                if along < 0.25:
                    self.n_wall_arrivals += 1
                    self.log(f'at {t} by the wall ahead ({w:.2f} m) - position estimate was {along:.2f} m short')
                    self.arrive_cell(t)
                    return
                if self._wall_check != (self.cur, t):
                    self._wall_check = (self.cur, t)
                    self.n_wall_checks += 1
                    self.log(f'wall ahead ({w:.2f} m) but estimate says {along:.2f} m to go to {t} '
                             f'-> hover, let the grid snap fix the position, try again')
                    self.phase, self.settle_t0, self.settle_fits0 = 'SETTLE', self.now(), self.snap_fits
                    self.n_settles += 1
                    return
        if d < self.best_d - 0.05:
            self.best_d, self.t_progress = d, self.now()
        elif self.now() - self.t_progress > self.stuck_s:
            self.on_stuck(t)

    def is_corner(self):
        """The current target path[0] is followed by a turn."""
        if len(self.path) < 2:
            return False
        a, b = self.path[0], self.path[1]
        return (b[0] - a[0], b[1] - a[1]) != self.last_dir

    def is_corner_at(self, c):
        """Having just arrived at c, the next leg (to path[0]) turns."""
        n = self.path[0]
        return n != c and (n[0] - c[0], n[1] - c[1]) != self.last_dir

    def wall_ahead(self, pose, axis):
        """Distance to a wall straight ACROSS the path ahead (spanning the drone's width), else None.
        Pillars/obstacles cover only part of the width and do not count."""
        lat = (-axis[1], axis[0])
        near, pts = None, []
        for px, py in self.scan_points(pose):
            al = px * axis[0] + py * axis[1]
            l = px * lat[0] + py * lat[1]
            if 0.05 < al < 1.0 and abs(l) < 0.45:
                pts.append((al, l))
                if abs(l) < 0.2 and (near is None or al < near):
                    near = al
        if near is None:
            return None
        band = [l for al, l in pts if al < near + 0.08]
        if len(band) >= 5 and max(band) - min(band) > 0.6:
            return near
        return None

    def arrive_cell(self, t):
        self._wall_check = None
        if t != self.cur:
            self.traversed.add(ekey(self.cur, t))
            if t in self.visited:
                self.n_known += 1
            else:
                self.n_new += 1
            self.cur = t
        self.path.pop(0)
        if t not in self.visited:
            self.mark_visited(t)
            if self.in_arena(t):
                self.start_measure()
                return
        if self.path:
            # Hover briefly before turning a corner or retrying a doorway: the grid snap fixes the along-track
            # position only while hovering, and at a corner the along-track error becomes the cross-track
            # error of the next leg (= hitting the next door frame).
            if self.settle_next or self.is_corner_at(t):
                self.settle_next = False
                self.n_settles += 1
                self.phase, self.settle_t0, self.settle_fits0 = 'SETTLE', self.now(), self.snap_fits
                return
            self.begin_leg()
            return
        if self.returning and self.cur == self.pad:
            self.t_explore_end = self.now()
            self.log(f'back on the pad -> LAND')
            self.set_state('LAND')
            return
        if self.nudge_pending():
            return
        self.phase = 'DECIDE'

    def resync_cell(self):
        """The position belief puts the drone clearly inside another cell than the bookkeeping (`cur`) says —
        pushed there by a slide around an obstacle. Continue from the cell it is really in. Trusting the belief
        for this is justified since the side-wall tracking: 0 wrong-cell samples in four 15x15 runs."""
        pose = self.world_pose()
        if pose is None:
            return False
        b = (int(math.floor(pose[0])), int(math.floor(pose[1])))
        fx, fy = pose[0] - b[0], pose[1] - b[1]
        if b == self.cur or not self.in_arena(b) or min(fx, 1 - fx, fy, 1 - fy) < 0.12:
            return False
        self.n_resyncs += 1
        self.log(f'position says cell {b}, bookkeeping says {self.cur} -> continuing from {b}')
        if abs(b[0] - self.cur[0]) + abs(b[1] - self.cur[1]) == 1:
            self.traversed.add(ekey(self.cur, b))
        self.cur, self.path, self.dodging, self._wall_check = b, [], False, None
        if b not in self.visited:
            self.n_new += 1
            self.mark_visited(b)
            self.start_measure()
        else:
            self.phase = 'DECIDE'
        return True

    def on_stuck(self, t):
        if self.resync_cell():
            return
        k = ekey(self.cur, t) if t != self.cur else None
        n = self.stuck_count.get(k, 0) + 1
        self.stuck_count[k] = n
        # a corridor we have already flown through gets more tries: it is passable, we are just off-centre.
        # The entrance is known to be open (rules): never give up on it, keep re-centring.
        limit = 3 if k in self.traversed else 2
        if k is not None and {self.cur, t} == {self.pad, self.entry}:
            limit = 10 ** 6
        if k is not None and n >= limit:
            self.log(f'cannot pass {self.cur}->{t} ({n} tries) -> treating that edge as blocked for now, re-planning')
            self.blocked.add(k)
            self.path = [self.cur]                       # back to the centre of the current cell
            self.begin_leg()
            return
        if k is None:
            if n >= 3:                                   # cannot even re-centre: decide from here
                self.path, self.phase = [], 'DECIDE'
            self.best_d, self.t_progress = float('inf'), self.now()
            return
        self.log(f'no progress towards {t} for {self.stuck_s:.0f} s (safety_filter?) -> re-centre, settle, retry')
        self.path.insert(0, self.cur)                    # fly back to the centre of this cell first,
        self.settle_next = True                          # hover there so the grid snap fixes the position
        self.begin_leg()

    # ---- measuring a cell
    def start_measure(self):
        self.phase = 'MEASURE'
        self.measure_from = self.scan_seq
        self.votes = {}

    def finish_measure(self, pose):
        res = self.measure_cell(self.cur, pose, self.votes)
        txt = ' '.join(f'{n}:{"W" if res[d] == gt.WALL else "O" if res[d] == gt.OPEN else "?"}'
                       for n, d in (('N', (0, 1)), ('E', (1, 0)), ('S', (0, -1)), ('W', (-1, 0))))
        self.log(f'  LiDAR look at {self.cur}: {txt}')
        self.phase = 'DECIDE'

    # ---- nudge: move 0.25 m towards an uncertain edge, look again, come back
    def start_nudge(self, cell, d, why):
        k = ekey(cell, (cell[0] + d[0], cell[1] + d[1]))
        self.rechecked.add(k)
        self.n_rechecks += 1
        if cell != self.cur:
            path = self.plan(self.cur, cell)
            if path is None:
                return False
            self.pending_nudge = (cell, d, why)
            self.start_path(path[1:], new=False)
            return True
        self.pending_nudge = None
        self.log(f'{why}: re-checking edge {cell}->{(cell[0] + d[0], cell[1] + d[1])} from 0.25 m closer')
        self.nudge = (d, self.now())
        self.phase = 'NUDGE'
        return True

    def nudge_pending(self):
        pn = getattr(self, 'pending_nudge', None)
        if pn and pn[0] == self.cur:
            self.pending_nudge = None
            self.log(f'{pn[2]}: re-checking edge {self.cur}->{(self.cur[0] + pn[1][0], self.cur[1] + pn[1][1])} '
                     f'from 0.25 m closer')
            self.nudge = (pn[1], self.now())
            self.phase = 'NUDGE'
            return True
        return False

    def nudge_step(self, pose):
        d, t0 = self.nudge
        cx, cy = self.cur[0] + 0.5, self.cur[1] + 0.5
        if self.phase == 'NUDGE':
            dist = self.fly_to(pose, cx + self.nudge_dist * d[0], cy + self.nudge_dist * d[1], 0.2, None,
                               center=False)
            # a real wall stops us at the safety distance: that is fine, look from wherever we are
            if dist < 0.06 or self.now() - t0 > 5.0:
                self.nudge_votes = [self.ray_check(self.cur, d, pose)]
                self.nudge_seq = self.scan_seq
                self.phase = 'NUDGE_LOOK'                # hold here while a few more scans arrive
                self.nudge = (d, self.now())
        else:
            if self.scan_seq - self.nudge_seq < self.measure_scans and self.now() - t0 < 4.0:
                self.fly_to(pose, cx + self.nudge_dist * d[0], cy + self.nudge_dist * d[1], 0.2, None,
                            center=False)
                if getattr(self, '_last_nudge_seq', -1) != self.scan_seq:
                    self._last_nudge_seq = self.scan_seq
                    self.nudge_votes.append(self.ray_check(self.cur, d, pose))
                return
            v = [x for x in self.nudge_votes if x != gt.UNKNOWN]
            nb = (self.cur[0] + d[0], self.cur[1] + d[1])
            if v:
                st = gt.WALL if v.count(gt.WALL) > v.count(gt.OPEN) else gt.OPEN
                # the closer look counts double
                self.obs.setdefault(ekey(self.cur, nb), []).extend([st, st])
                self.log(f'  closer look: {"WALL" if st == gt.WALL else "OPEN"}')
            else:
                self.log('  closer look: still unclear -> keeping the map reading')
            self.phase = 'DECIDE'

    # ---- decisions
    def passable(self, a, b, allow_blocked=False):
        """Allowed moves for A*: through edges flown before, or OPEN edges between visited cells.
        allow_blocked: also through edges we failed to pass (fallback when nothing else reaches home)."""
        k = ekey(a, b)
        if k in self.blocked and (not allow_blocked or self.stuck_count.get(k, 0) >= self.give_up_tries):
            return False             # given up for good after give_up_tries failures (no endless retry loop)
        if k in self.traversed:
            return True
        if {a, b} == {self.pad, self.entry}:
            return True
        return a in self.visited and b in self.visited and self.edge_state(a, b) == gt.OPEN

    def neighbours(self, c):
        d = self.last_dir
        for dx, dy in (d, (-d[1], d[0]), (d[1], -d[0]), (-d[0], -d[1])):     # straight, left, right, back
            yield (c[0] + dx, c[1] + dy), (dx, dy)

    def decide(self, pose):
        cur = self.cur
        if self.returning:
            self.go_home()                               # route home was interrupted: re-plan with A*
            return
        if self.look_first and self.room_look():
            return
        # 1. an open, unvisited neighbour right here (depth-first flavour: straight, left, right)
        unclear = []
        for nb, d in self.neighbours(cur):
            if nb in self.visited or not self.in_arena(nb):
                continue
            st = self.edge_state(cur, nb)
            if st == gt.OPEN:
                self.start_path([nb], new=True)
                return
            if st == gt.UNKNOWN and ekey(cur, nb) not in self.rechecked:
                unclear.append(d)
        # 2. unclear edge here: closer look
        if unclear and self.in_arena(cur):
            self.start_nudge(cur, unclear[0], 'unclear edge')
            return
        # 3. A* to the nearest frontier
        best = self.nearest_frontier(lambda st, k: st == gt.OPEN)
        if best:
            path, nb = best
            self.log(f'A* to frontier: {cur} -> {path[-1]} -> {nb} ({len(path) - 1} known cells)')
            self.start_path(path[1:] + [nb], new=True)
            return
        best = self.nearest_frontier(lambda st, k: st == gt.UNKNOWN and k not in self.rechecked)
        if best:
            path, nb = best
            v = path[-1]
            self.start_nudge(v, (nb[0] - v[0], nb[1] - v[1]), 'unclear frontier edge')
            return
        # 4. re-check pass: conflicting readings between two visited cells, then every wall between a
        #    visited and an unvisited cell, get one closer look each
        if self.n_rechecks < self.max_rechecks:
            # a doorway we gave up on but the LiDAR says is open: one more try (now better centred)
            best = self.nearest_frontier(lambda st, k: k in self.blocked and k not in self.retried_blocked
                                         and self.obs.get(k)
                                         and self.obs[k].count(gt.OPEN) > self.obs[k].count(gt.WALL))
            if best:
                path, nb = best
                k = ekey(path[-1], nb)
                self.retried_blocked.add(k)
                self.blocked.discard(k)
                self.stuck_count[k] = 0
                self.n_rechecks += 1
                self.log(f'retrying blocked doorway {path[-1]}->{nb} (LiDAR says open)')
                self.start_path(path[1:] + [nb], new=True)
                return
            best = self.nearest_conflict()
            if best:
                path, d = best
                self.start_nudge(path[-1], d, 'conflicting readings')
                return
            best = self.nearest_frontier(lambda st, k: st == gt.WALL and k not in self.rechecked
                                         and k not in self.blocked)
            if best:
                path, nb = best
                v = path[-1]
                self.start_nudge(v, (nb[0] - v[0], nb[1] - v[1]), 'final re-check of a wall next to an unvisited cell')
                return
        # 5. nothing left
        n = len([c for c in self.visited if self.in_arena(c)])
        self.log(f'exploration complete: {n}/{self.W * self.H} cells visited -> A* home')
        self.go_home()

    def nearest_frontier(self, accept):
        """Visited cell v with an unvisited arena neighbour nb whose edge passes accept(state, key).
        Candidates sorted by straight-line distance; the 8 closest are planned with A*; shortest wins."""
        cands = []
        for v in self.visited:
            if not self.in_arena(v):
                continue
            for d in ((0, 1), (1, 0), (0, -1), (-1, 0)):
                nb = (v[0] + d[0], v[1] + d[1])
                if nb in self.visited or not self.in_arena(nb):
                    continue
                k = ekey(v, nb)
                if accept(self.edge_state(v, nb), k):
                    cands.append((abs(v[0] - self.cur[0]) + abs(v[1] - self.cur[1]), v, nb))
        cands.sort()
        best = None
        for _, v, nb in cands[:8]:
            p = self.plan(self.cur, v)
            if p is not None and (best is None or len(p) < len(best[0])):
                best = (p, nb)
        return best

    def nearest_conflict(self):
        """Edge between two visited cells whose close looks disagree (tie), not yet re-checked."""
        best = None
        for v in self.visited:
            if not self.in_arena(v):
                continue
            for d in ((0, 1), (1, 0)):
                nb = (v[0] + d[0], v[1] + d[1])
                k = ekey(v, nb)
                if (nb not in self.visited or k in self.rechecked or k in self.traversed
                        or not self.obs.get(k) or self.edge_state(v, nb) != gt.UNKNOWN):
                    continue
                p = self.plan(self.cur, v)
                if p is not None and (best is None or len(p) < len(best[0])):
                    best = (p, d)
        return best

    def plan(self, a, b):
        """A* over known-safe edges; if that finds nothing, also through doorways we once failed to pass
        (they were flown through or look open — being off-centre is the usual reason we got stuck)."""
        p = gt.astar(a, b, self.passable)
        if p is None:
            p = gt.astar(a, b, lambda x, y: self.passable(x, y, allow_blocked=True))
        return p

    def go_home(self):
        self.returning = True
        self.pending_nudge = None
        path = self.plan(self.cur, self.entry)
        self.home_tries = getattr(self, 'home_tries', 0) + 1
        if path is None and self.home_tries <= 3:
            # last resort before landing inside the maze (that loses the autonomous-exit points): also through
            # doorways given up during exploration — they were usually flown before and only failed off-centre
            path = gt.astar(self.cur, self.entry,
                            lambda a, b: ekey(a, b) in self.blocked or self.passable(a, b))
            if path is not None:
                self.log(f'A* home only through given-up doorways (attempt {self.home_tries}/3) - trying')
                # give each of those doorways its full set of tries again (with settle + re-centre between);
                # before, the old failure count meant ONE try per attempt and the drone landed inside
                for a, b in zip(path, path[1:]):
                    if ekey(a, b) in self.blocked:
                        self.stuck_count[ekey(a, b)] = 0
                        self.blocked.discard(ekey(a, b))
        if path is None:
            self.log('no known route home?! landing here')
            self.t_explore_end = self.now()
            self.set_state('LAND')
            return
        self.log(f'A* home: {len(path) - 1} cells to the entry, then the pad')
        self.start_path(path[1:] + [self.pad], new=False)

    def mark_visited(self, cell):
        self.visited.add(cell)
        if not self.in_arena(cell):
            return
        n = len([c for c in self.visited if self.in_arena(c)])
        el = self.now() - self.t_explore
        self.log(f'visited cell {cell}  [{n}/{self.W * self.H}]  flight time {el:.0f} s')
        self.gz_marker(n, cell, (0.1, 0.85, 0.2, 0.55))

    # ------------------------------------------------------------ visualisation
    def gz_marker(self, mid, cell, rgba):
        """Green tile on the Gazebo floor (needs the Gazebo GUI; silently skipped headless)."""
        if not self.gz_markers:
            return
        r, g, b, a = rgba
        req = (f'action: ADD_MODIFY, ns: "visited", id: {mid}, type: BOX, '
               f'pose: {{position: {{x: {cell[0] + 0.5}, y: {cell[1] + 0.5}, z: 0.02}}}}, '
               f'scale: {{x: 0.86, y: 0.86, z: 0.01}}, '
               f'material: {{ambient: {{r: {r}, g: {g}, b: {b}, a: {a}}}, diffuse: {{r: {r}, g: {g}, b: {b}, a: {a}}}}}')
        try:
            subprocess.Popen(['gz', 'service', '-s', '/marker', '--reqtype', 'gz.msgs.Marker',
                              '--reptype', 'gz.msgs.Empty', '--timeout', '1000', '--req', req],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError:
            self.gz_markers = False

    def current_walls(self, final=False):
        if self.map is None or self.p0 is None:
            return None
        return self.belief_walls(final)

    def publish_grid(self):
        walls = self.current_walls()
        if walls is None:
            return
        self.pub_grid.publish(String(data=json.dumps(
            {'size': [self.W, self.H], 'walls': walls, 'visited': sorted(self.visited),
             'state': self.state, 'grid_alignment': self.corr})))
        ma = MarkerArray()
        now = self.get_clock().now().to_msg()

        def mk(ns, mid, typ, rgba, scale):
            m = Marker()
            m.header.frame_id, m.header.stamp = 'map', now
            m.ns, m.id, m.type, m.action = ns, mid, typ, Marker.ADD
            m.color = ColorRGBA(r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3]))
            m.scale.x = m.scale.y = m.scale.z = scale
            m.pose.orientation.w = 1.0
            return m

        def pt(x, y, z=0.05):
            mx, my = self.world_to_map(float(x), float(y))
            return Point(x=float(mx), y=float(my), z=float(z))

        # visited cells as squares drawn in the grid-aligned frame (so they line up with the walls)
        cells = mk('visited', 0, Marker.TRIANGLE_LIST, (0.1, 0.85, 0.2, 0.40), 1.0)
        for c in self.visited:
            if not self.in_arena(c):
                continue
            a, b, cc, d = (pt(c[0] + 0.1, c[1] + 0.1, 0.0), pt(c[0] + 0.9, c[1] + 0.1, 0.0),
                           pt(c[0] + 0.9, c[1] + 0.9, 0.0), pt(c[0] + 0.1, c[1] + 0.9, 0.0))
            cells.points += [a, b, cc, a, cc, d]
        lines = {gt.WALL: mk('walls', 1, Marker.LINE_LIST, (0.9, 0.1, 0.1, 1.0), 0.06),
                 gt.UNKNOWN: mk('unknown', 2, Marker.LINE_LIST, (0.6, 0.6, 0.6, 0.6), 0.02)}
        for j, row in enumerate(walls['h']):
            for i, st in enumerate(row):
                if st in lines:
                    lines[st].points += [pt(i, j), pt(i + 1, j)]
        for j, row in enumerate(walls['v']):
            for i, st in enumerate(row):
                if st in lines:
                    lines[st].points += [pt(i, j), pt(i, j + 1)]
        grid = mk('grid', 3, Marker.LINE_LIST, (1, 1, 1, 0.25), 0.01)
        for k in range(self.W + 1):
            grid.points += [pt(k, 0), pt(k, self.H)]
        for k in range(self.H + 1):
            grid.points += [pt(0, k), pt(self.W, k)]
        ma.markers = [m for m in (cells, lines[gt.WALL], lines[gt.UNKNOWN], grid) if m.points]
        if self.path:
            route = mk('route', 4, Marker.LINE_STRIP, (0.2, 0.5, 1.0, 0.9), 0.05)
            route.points = [pt(c[0] + 0.5, c[1] + 0.5, 0.1) for c in [self.cur] + self.path]
            ma.markers.append(route)
        # camera detections (only with camera:=true): survivors orange, low obstacles purple, with a label
        for k, v in enumerate(self.survivors):
            m = mk('survivors', 100 + k, Marker.CYLINDER, (1.0, 0.5, 0.0, 0.9), 0.3)
            m.scale.z = 0.2
            m.pose.position = pt(v['x'], v['y'], 0.1)
            t = mk('survivor_labels', 200 + k, Marker.TEXT_VIEW_FACING, (1.0, 0.7, 0.2, 1.0), 0.3)
            t.pose.position = pt(v['x'], v['y'], 0.5)
            t.text = f"SURVIVOR ({v['cell'][0]},{v['cell'][1]})"
            ma.markers += [m, t]
        for k, v in enumerate(self.cam_obstacles):
            m = mk('camera_obstacles', 300 + k, Marker.CYLINDER, (0.7, 0.2, 1.0, 0.9), 0.24)
            m.scale.z = 0.3
            m.pose.position = pt(v['x'], v['y'], 0.15)
            t = mk('camera_obstacle_labels', 400 + k, Marker.TEXT_VIEW_FACING, (0.8, 0.5, 1.0, 1.0), 0.25)
            t.pose.position = pt(v['x'], v['y'], 0.5)
            t.text = 'low obstacle'
            ma.markers += [m, t]
        self.pub_mk.publish(ma)

    # ------------------------------------------------------------ results
    def finish(self):
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        out = os.path.join(self.out_root, f'{self.world_name}_{stamp}')
        os.makedirs(out, exist_ok=True)
        walls = self.current_walls(final=True) or gt.empty_walls(self.W, self.H)
        t_end = self.t_land or self.now()
        flight = (t_end - self.t_takeoff) if self.t_takeoff else 0.0
        explore = ((self.t_explore_end or t_end) - self.t_explore) if self.t_explore else 0.0
        wall_s = time.time() - self.w_explore if self.w_explore else 0.0
        sim = self.sim_t is not None
        n_cells = len([c for c in self.visited if self.in_arena(c)])
        result = {'world': self.world_name, 'size': [self.W, self.H], 'walls': walls,
                  'visited': sorted(self.visited), 'cells_visited': n_cells,
                  'moves_new': self.n_new, 'moves_known': self.n_known, 'rechecks': self.n_rechecks,
                  'distance_m': round(self.dist, 1), 'flight_time_s': round(flight, 1),
                  'near_touches': self.touches, 'closest_m': round(self.closest, 2),
                  'explore_time_s': round(explore, 1), 'wall_clock_explore_s': round(wall_s, 1),
                  'clock': 'simulation (= real-world)' if sim else 'wall',
                  'grid_alignment': {'rot_deg': math.degrees(self.corr[0]), 'dx': self.corr[1], 'dy': self.corr[2]}}
        if self.end_reason:
            result['end_reason'] = self.end_reason
        lines = [f'AirMouse mission result — {self.world_name} — {stamp}',
                 *([f'!! MISSION ENDED EARLY: {self.end_reason}'] if self.end_reason else []),
                 f'cells visited: {n_cells} / {self.W * self.H}',
                 f'moves: {self.n_new} to new cells + {self.n_known} through known cells (A*), '
                 f'{self.n_rechecks} close re-checks, {self.n_settles} settle hovers, '
                 f'{self.n_wall_arrivals} arrivals by the wall ahead, {self.n_wall_checks} wall-ahead re-checks',
                 f'side-wall position corrections while moving: {self.n_track} applied, {self.n_track_rej} rejected',
                 f'arrivals beside an obstacle: {self.n_side_arrivals}; cell bookkeeping corrected from the '
                 f'position: {self.n_resyncs}',
                 f'distance flown: {self.dist:.0f} m',
                 f'near-touches (LiDAR return inside rotor reach {self.touch_dist:.2f} m): {self.touches}, '
                 f'closest {self.closest:.2f} m',
                 f'REAL-WORLD FLIGHT TIME (takeoff -> landed): {flight / 60:.1f} min ({flight:.0f} s)'
                 + ('   [simulation clock]' if sim else ''),
                 f'  of which exploring: {explore / 60:.1f} min'
                 + (f'   (this sim took {wall_s / 60:.1f} min of computer time)' if sim else ''),
                 f'grid alignment to map: rot {math.degrees(self.corr[0]):+.2f} deg, '
                 f'shift ({self.corr[1]:+.2f}, {self.corr[2]:+.2f}) m', '',
                 'Map built in flight (# = wall, ? = unknown, v = visited):',
                 gt.ascii_map(walls, self.W, self.H, {c: 'v' for c in self.visited if self.in_arena(c)},
                              self.entry[0])]
        result['survivors'] = self.survivors
        result['camera_obstacles'] = self.cam_obstacles
        if self.avoid_topic or self.survivors or self.cam_frames:
            if len(self.cam_cov) == self.W * self.H:
                cv = [int(ch) for ch in self.cam_cov]
                result['camera_floor_coverage'] = self.cam_cov
                lines += ['', f'CAMERA: looked at {self.n_looks} cells before entering them (floor not seen yet) and at '
                              f'{self.n_room_looks} cells across a room; cells with under 30 % of the floor seen '
                              f'at the end: {sum(1 for v in cv if v < 3)}']
            lines += ['', f'CAMERA: survivors found: {len(self.survivors)}'
                          + ''.join(f"\n  survivor in cell ({v['cell'][0]}, {v['cell'][1]}) at ({v['x']:.2f}, {v['y']:.2f}) m"
                                    f" - {v['frames']} frames" for v in self.survivors),
                      f'CAMERA: obstacles below the LiDAR plane: {len(self.cam_obstacles)}'
                      + ''.join(f"\n  obstacle at ({o['x']:.2f}, {o['y']:.2f}) m, cell ({o['cell'][0]}, {o['cell'][1]})"
                                for o in self.cam_obstacles)]
        if self.truth_file and os.path.exists(self.truth_file):
            truth = json.load(open(self.truth_file))
            if self.avoid_topic or self.survivors or self.cam_frames:
                tc = [tuple(v['cell']) for v in truth.get('survivors', [])]
                fc = [tuple(v['cell']) for v in self.survivors]
                good = [c for c in fc if c in tc]
                result['survivor_score'] = {'truth': len(tc), 'correct_cell': len(good),
                                            'wrong_cell_or_false': len(fc) - len(good),
                                            'missed': [list(c) for c in tc if c not in fc]}
                lines += [f'SURVIVOR SCORE: {len(good)}/{len(tc)} in the correct cell, '
                          f'{len(fc) - len(good)} wrong cell / false alarm, '
                          f'missed: {[c for c in tc if c not in fc] or "none"}']
                low = [o for o in truth.get('obstacles', []) if o.get('h', 9) < 1.35]
                hit = [o for o in low if any(math.hypot(o['x'] - c['x'], o['y'] - c['y']) < 0.4
                                             for c in self.cam_obstacles)]
                extra = [c for c in self.cam_obstacles
                         if not any(math.hypot(o['x'] - c['x'], o['y'] - c['y']) < 0.4 for o in low)]
                result['camera_obstacle_score'] = {'truth_low': len(low), 'found': len(hit), 'extra': len(extra)}
                lines += [f'CAMERA OBSTACLE SCORE: {len(hit)}/{len(low)} low obstacles found, {len(extra)} extra '
                          f'(extra = seen by the camera where the truth file has none)']
            sc = gt.score(walls, truth['walls'], self.W, self.H)
            result['score'] = sc
            lines += ['', 'Ground truth (for scoring only — S = survivor):',
                      gt.ascii_map(truth['walls'], self.W, self.H,
                                   {tuple(s['cell']): 'S' for s in truth['survivors']}, self.entry[0]),
                      '', f'GRID SCORE (judge-style, all 4 edges of a 1 m cell correct): '
                          f'{sc["cells_correct"]}/{sc["cells_total"]} = {sc["grid_score_pct"]:.1f} %',
                      f'edge accuracy: {sc["edges_correct"]}/{sc["edges_total"]} = {sc["edge_accuracy_pct"]:.1f} %',
                      f'≈ NIDAR mapping points: {220 * sc["grid_score_pct"] / 100:.0f} / 220']
            if sc['wrong_cells']:
                lines.append(f'wrong cells: {sc["wrong_cells"][:40]}{" ..." if len(sc["wrong_cells"]) > 40 else ""}')
        json.dump(result, open(os.path.join(out, 'grid.json'), 'w'))
        text = '\n'.join(lines)
        open(os.path.join(out, 'report.txt'), 'w').write(text + '\n')
        try:
            subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', os.path.join(out, 'map'),
                            '--ros-args', '-p', 'save_map_timeout:=10.0'],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=40)
        except Exception as e:
            self.log(f'map_saver failed: {e}')
        self.log('\n' + text)
        self.log(f'results saved in {out}  (report.txt, grid.json, map.pgm/map.yaml)')


def main():
    rclpy.init()
    n = MazeExplorer()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            n.pub_cmd.publish(Twist())
        except Exception:
            pass
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
