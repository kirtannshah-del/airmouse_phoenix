"""depth_obstacles — obstacles the 2D LiDAR cannot see, from the forward depth camera (RealSense D435i).

The RPLIDAR sees one horizontal plane, 0.30 m above the body. Anything that ends BELOW that plane but is tall
enough to hit the frame or the legs (a low pillar, a box, a chair back) is invisible to it. This node:

  depth image -> points in the level body frame -> keep those at the drone's own height (z_low..z_high)
              -> "camera scan": nearest such point per LiDAR bearing
              -> CAMERA-ONLY obstacle = a camera point that the LiDAR does not know:
                   * no return of the current scan within `lidar_match` m of it, AND
                   * no occupied cell of the SLAM map (built from LiDAR only) within `map_match` m of it.
                 The second test is what removes wall ENDS: seen edge-on, a 2 cm wall is a few camera pixels wide
                 but falls between two 1-degree LiDAR beams (false obstacle at a wall end, 6x6 test 2026-11-10);
                 the map has that wall from other viewpoints. A low obstacle never enters the LiDAR map.
  camera-only points are remembered in the arena frame (5 cm cells, position from /airmouse/pose_belief),
  because the camera only looks forward and the drone also flies sideways / backwards past them later.
  Remembered cells are checked against the map again later and dropped if the map now has a wall there.

  /scan_fused = /scan with the camera-only obstacles (seen now + remembered) written into it.
      -> safety_filter and the explorer's sliding-window avoidance use /scan_fused
      -> SLAM, wall detection and the grid snap keep the pure LiDAR /scan (obstacles are not walls)
  /airmouse/camera_obstacles = JSON list of remembered obstacles (arena x, y, cell), 1 Hz

If the camera or the position belief is missing, /scan_fused is simply /scan (never worse than LiDAR only).
"""
import json
import math
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from airmouse.camera_geom import Pinhole, depth_m


class DepthObstacles(Node):
    def __init__(self):
        super().__init__('depth_obstacles')
        P = self.declare_parameter
        self.cam_x = P('cam_x', 0.12).value               # camera on the body (m), pitch down (rad)
        self.cam_z = P('cam_z', 0.0).value
        self.cam_pitch = P('cam_pitch', 0.4363).value
        self.z_low = P('z_low', -0.30).value               # height band of the airframe rel. to base_link (m)
        self.z_high = P('z_high', 0.20).value
        self.max_range = P('max_range', 2.5).value         # camera obstacles farther than this are ignored
        self.min_range = P('min_range', 0.30).value
        self.lidar_match = P('lidar_match', 0.20).value    # LiDAR return this close = the LiDAR sees it too
        self.map_match = P('map_match', 0.15).value        # occupied map cell this close = a wall, not an obstacle
        self.min_hits = P('min_hits', 4).value             # frames a 5 cm cell must be seen before it is remembered
        # A remembered obstacle is only as well placed as the position belief was when it was seen (0.1-0.2 m).
        # 15x15 run 2026-11-10 20:22: one remembered 0.2 m too near blocked a cell centre, another was passed
        # with a TRUE gap of 0.26 m (rotor reach 0.33 m). So: (1) remembered cells the camera now looks straight
        # through are forgotten (the obstacle is re-remembered where it is seen now); (2) remembered cells CAN be
        # written into the fused scan `mem_margin` nearer and wider than they are.
        # mem_margin stays 0: with 0.06 (15x15 run 2026-11-11 02:38) the obstacle at (5.5, 14) (r 0.12) reached
        # 0.17 m beyond its real surface; the 0.76 m gap to the wall then measured 0.66 m, under the 0.68 m the
        # sliding window needs, both ways out of the room were given up and the drone landed inside (103/225).
        # Each 5 cm cell is already drawn +-5 cm wide, which is the only padding this maze has room for.
        self.mem_margin = P('mem_margin', 0.0).value
        self.through = P('see_through', 0.12).value        # depth this much beyond a remembered cell = it is not there
        self.n_forgot = 0
        self.cell = 0.05
        self.pin = None
        self.scan = None
        self.belief = None            # (x, y, yaw, wall time)
        self.steady = False
        self.cam_bins = None          # (r per LiDAR bin, wall time) camera-only obstacles seen in the last frame
        # MAP-frame cell (ix, iy) -> [hits, arena x, arena y].  The memory lives in the SLAM map frame and is
        # read back with the SLAM pose, NOT the grid-snapped belief: what matters when passing an obstacle is
        # where it is relative to the drone, and the SLAM pose is consistent with itself over a few metres,
        # while the grid snap changes by 5-10 cm from cell to cell (15x15 run 2026-11-11 04:14: belief 0.12 m
        # short along the track at (11,6)-(11,7), obstacle remembered 0.13 m too near, room exit refused).
        # The arena position (belief at the sighting) is kept only for the report.
        self.mem = {}
        self.mem_xy = np.zeros((0, 2))                     # confirmed cells (arena x, y), cached for the fusion
        self.map = None               # (occupied bool array, origin x, y, resolution)
        self.reported = []
        self.n_frames = self.n_wall = 0
        self.tf = Buffer(cache_time=Duration(seconds=10))
        TransformListener(self.tf, self)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', self.on_depth,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/airmouse/pose_belief', self.on_belief, 10)
        self.pub = self.create_publisher(LaserScan, '/scan_fused', qos_profile_sensor_data)
        self.pub_obs = self.create_publisher(String, '/airmouse/camera_obstacles', 10)
        self.create_timer(1.0, self.housekeeping)
        self.get_logger().info(f'depth_obstacles up: height band {self.z_low:+.2f}..{self.z_high:+.2f} m, '
                               f'range {self.min_range}-{self.max_range} m')

    # ------------------------------------------------------------ inputs
    def on_info(self, m):
        if self.pin is None and m.k[0] > 0:
            self.pin = Pinhole(m, self.cam_x, self.cam_z, self.cam_pitch, step=3)
            self.get_logger().info(f'camera: {m.width}x{m.height}, fx {m.k[0]:.0f}')

    def on_map(self, m):
        occ = np.asarray(m.data, dtype=np.int8).reshape(m.info.height, m.info.width) > 50
        self.map = (occ, m.info.origin.position.x, m.info.origin.position.y, m.info.resolution)

    def on_belief(self, m):
        try:
            g = json.loads(m.data)
        except ValueError:
            return
        p = g.get('pose')
        if not p:
            return
        if self.belief is not None:
            dyaw = abs(math.atan2(math.sin(p[2] - self.belief[2]), math.cos(p[2] - self.belief[2])))
            self.steady = dyaw < 0.02                # per belief message (10 Hz): not turning
        self.belief = (p[0], p[1], p[2], time.time())

    def map_pose(self):
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def in_map(self, mx, my):
        """True where the LiDAR map has an occupied cell within map_match of the map-frame points."""
        if self.map is None:
            return np.zeros(len(mx), dtype=bool)
        occ, ox, oy, res = self.map
        k = int(math.ceil(self.map_match / res))
        ix = np.floor((np.asarray(mx) - ox) / res).astype(int)
        iy = np.floor((np.asarray(my) - oy) / res).astype(int)
        out = np.zeros(len(ix), dtype=bool)
        h, w = occ.shape
        for n, (a, b) in enumerate(zip(ix.tolist(), iy.tolist())):
            if 0 <= a < w and 0 <= b < h:
                out[n] = bool(occ[max(0, b - k):b + k + 1, max(0, a - k):a + k + 1].any())
        return out

    def on_depth(self, m):
        self.n_frames += 1
        if self.pin is None or self.scan is None or self.n_frames % 2:      # every 2nd frame: 3 Hz is plenty
            return
        try:
            self.process_depth(m)
        except Exception as e:                      # a bad frame must never stop the scan passing through
            self.get_logger().warn(f'depth frame skipped: {e}', throttle_duration_sec=10.0)

    def process_depth(self, m):
        sc = self.scan
        n = len(sc.ranges)
        d = depth_m(m)
        if self.mem and self.belief is not None and self.steady and time.time() - self.belief[3] < 1.0:
            self.forget_seen_through(d)
        xb, yb, zb = self.pin.body_points(d)
        r = np.hypot(xb, yb)
        keep = np.isfinite(r) & (zb > self.z_low) & (zb < self.z_high) & (r > self.min_range) & (r < self.max_range)
        bins_r = np.full(n, np.inf, dtype=np.float32)
        if keep.sum() >= 3:
            x, y, r = xb[keep], yb[keep], r[keep]
            # nearest structure per LiDAR bearing (3rd-nearest point: one stray pixel is not an obstacle)
            b = np.round((np.arctan2(y, x) - sc.angle_min) / sc.angle_increment).astype(int) % n
            order = np.lexsort((r, b))
            b, r, x, y = b[order], r[order], x[order], y[order]
            ub, start, cnt = np.unique(b, return_index=True, return_counts=True)
            idx = start[cnt >= 3] + 2
            ub, x, y, r = ub[cnt >= 3], x[idx], y[idx], r[idx]
            if len(x):
                # 1) the current LiDAR scan does not have it
                lr = np.asarray(sc.ranges, dtype=np.float32)
                la = sc.angle_min + np.arange(n) * sc.angle_increment
                ok = np.isfinite(lr)
                lx, ly = lr[ok] * np.cos(la[ok]), lr[ok] * np.sin(la[ok])
                only = np.ones(len(x), dtype=bool)
                if len(lx):
                    d2 = (x[:, None] - lx[None, :]) ** 2 + (y[:, None] - ly[None, :]) ** 2
                    only = d2.min(axis=1) > self.lidar_match ** 2
                # 2) the LiDAR-built map does not have it either (wall ends seen edge-on)
                mp = self.map_pose()
                mx = my = None
                if mp is not None and only.any():
                    c, s = math.cos(mp[2]), math.sin(mp[2])
                    mx, my = mp[0] + c * x - s * y, mp[1] + s * x + c * y
                    wall = self.in_map(mx, my)
                    self.n_wall += int((only & wall).sum())
                    only &= ~wall
                bins_r[ub[only]] = r[only]
                if (only.any() and mx is not None and self.belief is not None and self.steady
                        and time.time() - self.belief[3] < 1.0):
                    self.remember(x[only], y[only], mx[only], my[only])
        self.cam_bins = (bins_r, time.time())

    def remember(self, x, y, mx, my):
        bx, by, yaw, _ = self.belief
        c, s = math.cos(yaw), math.sin(yaw)
        wx, wy = bx + c * x - s * y, by + s * x + c * y
        seen = {}
        for a, b_, u, v in zip(np.floor(mx / self.cell).astype(int).tolist(),
                               np.floor(my / self.cell).astype(int).tolist(), wx.tolist(), wy.tolist()):
            seen[(a, b_)] = (u, v)
        for k, (u, v) in seen.items():
            e = self.mem.get(k)
            if e is None:
                self.mem[k] = [1, u, v]
            else:
                e[0] = min(12, e[0] + 1)             # capped, so a stale cell is forgotten within ~2 s of looks

    def forget_seen_through(self, d):
        """Remembered cells the camera now looks straight THROUGH are stale (placed with an older, worse
        position). Positive evidence only: a valid depth clearly beyond the cell on the ray to it, at two
        heights of the airframe band. No depth (far, or a surface the camera cannot range) proves nothing."""
        mp = self.map_pose()
        if mp is None:
            return
        bx, by, yaw = mp
        c, s = math.cos(yaw), math.sin(yaw)
        keys = list(self.mem)
        dx = (np.array([k[0] for k in keys]) + 0.5) * self.cell - bx
        dy = (np.array([k[1] for k in keys]) + 0.5) * self.cell - by
        xb, yb = c * dx + s * dy, -s * dx + c * dy
        p = self.pin
        h, w = d.shape
        tested, through = np.zeros(len(keys), int), np.zeros(len(keys), int)
        for z in (-0.25, -0.12):
            X = (xb - p.cam_x) * p.c - (z - p.cam_z) * p.s            # along the optical axis (= depth value)
            Z = (xb - p.cam_x) * p.s + (z - p.cam_z) * p.c
            ok = (X > self.min_range) & (X < self.max_range)
            Xs = np.where(ok, X, 1.0)
            u, v = np.round(p.cx - p.fx * yb / Xs), np.round(p.cy - p.fy * Z / Xs)
            ok &= (u >= 5) & (u < w - 5) & (v >= 2) & (v < h - 2)
            idx = np.nonzero(ok)[0]
            if not len(idx):
                continue
            vi, ui = v[idx].astype(int), u[idx].astype(int)
            # nearest of three rays (the cell centre and 4 px either side): the edge of an obstacle stays
            dv = np.stack([d[vi, ui - 4], d[vi, ui], d[vi, ui + 4]])
            fin = np.isfinite(dv).all(axis=0)
            dv = np.where(fin, np.nanmin(np.where(np.isfinite(dv), dv, np.inf), axis=0), np.nan)
            tested[idx[fin]] += 1
            through[idx[fin & (dv > X[idx] + self.through)]] += 1
        for k, t_, th in zip(keys, tested.tolist(), through.tolist()):
            if t_ >= 1 and th == t_:
                e = self.mem[k]
                e[0] -= 2
                if e[0] <= 0:
                    del self.mem[k]
                    self.n_forgot += 1

    # ------------------------------------------------------------ fused scan
    def on_scan(self, m):
        self.scan = m
        out = LaserScan()
        out.header, out.angle_min, out.angle_max = m.header, m.angle_min, m.angle_max
        out.angle_increment, out.time_increment, out.scan_time = m.angle_increment, m.time_increment, m.scan_time
        out.range_min, out.range_max = m.range_min, m.range_max
        r = np.asarray(m.ranges, dtype=np.float32).copy()
        n = len(r)
        try:
            if self.cam_bins is not None and time.time() - self.cam_bins[1] < 1.5 and len(self.cam_bins[0]) == n:
                r = np.fmin(r, self.cam_bins[0])
            mp = self.map_pose() if len(self.mem_xy) else None
            if mp is not None:
                bx, by, yaw = mp
                c, s = math.cos(yaw), math.sin(yaw)
                dx, dy = self.mem_xy[:, 0] - bx, self.mem_xy[:, 1] - by
                d = np.hypot(dx, dy)
                near = (d < self.max_range) & (d > 0.05)
                if near.any():
                    d, dx, dy = d[near], dx[near], dy[near]
                    ang = np.arctan2(-s * dx + c * dy, c * dx + s * dy)          # bearing in the body frame
                    k0 = np.round((ang - m.angle_min) / m.angle_increment).astype(int)
                    half = np.maximum(1, (np.arctan2(self.cell + self.mem_margin, d) / m.angle_increment).astype(int))
                    d = np.maximum(0.06, d - self.mem_margin)
                    for kk, hh, dd in zip(k0.tolist(), half.tolist(), d.tolist()):
                        for k in range(kk - hh, kk + hh + 1):
                            if not dd >= r[k % n]:                               # also replaces inf / nan
                                r[k % n] = dd
        except Exception as e:
            self.get_logger().warn(f'fusion skipped: {e}', throttle_duration_sec=10.0)
            r = np.asarray(m.ranges, dtype=np.float32)
        out.ranges = r.tolist()
        out.intensities = []
        self.pub.publish(out)

    # ------------------------------------------------------------ memory upkeep + reporting
    def clusters(self):
        """Remembered cells grouped into obstacles (cells within 0.25 m of each other)."""
        groups = []
        for (ix, iy), (h, ax, ay) in self.mem.items():
            if h < self.min_hits:
                continue
            x, y = (ix + 0.5) * self.cell, (iy + 0.5) * self.cell          # map frame (grouping, fused scan)
            for g in groups:
                if math.hypot(g['mx'] - x, g['my'] - y) < 0.25:
                    w = g['hits'] + h
                    g['mx'], g['my'] = (g['mx'] * g['hits'] + x * h) / w, (g['my'] * g['hits'] + y * h) / w
                    g['x'], g['y'], g['hits'] = (g['x'] * g['hits'] + ax * h) / w, (g['y'] * g['hits'] + ay * h) / w, w
                    g['cells'] += 1
                    break
            else:
                groups.append({'mx': x, 'my': y, 'x': ax, 'y': ay, 'hits': h, 'cells': 1})   # x, y: arena (report)
        return [g for g in groups if g['cells'] >= 2]            # a single 5 cm cell is noise

    def housekeeping(self):
        # drop remembered cells where the LiDAR map has a wall by now
        if self.mem and self.map is not None:
            keys = list(self.mem)
            wall = self.in_map([(k[0] + 0.5) * self.cell for k in keys], [(k[1] + 0.5) * self.cell for k in keys])
            for k, w in zip(keys, wall.tolist()):
                if w:
                    del self.mem[k]
                    self.n_wall += 1
        gs = self.clusters()
        # only cells that belong to an obstacle (a cluster) go into the fused scan
        xy = [((ix + 0.5) * self.cell, (iy + 0.5) * self.cell) for (ix, iy), (h, _, _) in self.mem.items()
              if h >= self.min_hits]
        xy = [p for p in xy if any(math.hypot(g['mx'] - p[0], g['my'] - p[1]) < 0.30 for g in gs)]
        self.mem_xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        for g in gs:
            if not any(math.hypot(g['x'] - x, g['y'] - y) < 0.4 for x, y in self.reported):
                self.reported.append((g['x'], g['y']))
                self.get_logger().info(f'CAMERA OBSTACLE #{len(self.reported)} (below the LiDAR plane) at '
                                       f'({g["x"]:.2f}, {g["y"]:.2f}) m, cell ({int(g["x"] // 1)}, {int(g["y"] // 1)})')
        self.pub_obs.publish(String(data=json.dumps(
            {'frames': self.n_frames, 'rejected_as_wall': self.n_wall, 'forgotten_seen_through': self.n_forgot,
             'obstacles': [{'x': round(g['x'], 2), 'y': round(g['y'], 2),
                            'cell': [int(g['x'] // 1), int(g['y'] // 1)], 'hits': g['hits']} for g in gs]})))


def main():
    rclpy.init()
    n = DepthObstacles()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
