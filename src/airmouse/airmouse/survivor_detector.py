"""survivor_detector — find survivors with the forward RGB-D camera and put each one in an arena CELL.

  colour image -> "this pixel is a survivor" mask      (detector, pluggable)
  depth image  -> where each masked pixel is in the level body frame   (camera_geom.Pinhole)
  /airmouse/pose_belief -> the same points in the arena frame -> which 1 m cell each one falls in
  A cell counts one "sighting" per camera frame in which enough masked points fall inside it; a survivor is
  CONFIRMED when a cell (or a group of touching cells: a body can lie across an edge) has `confirm_frames`
  sightings, and is placed in the cell of the group with the most points.

  /airmouse/survivors  (std_msgs/String, JSON, 1 Hz): {"survivors": [{"cell": [i, j], "x": .., "y": .., "frames": n}], ...}
  maze_explorer puts them in the mission report and (sim) scores them against the truth file.

Detector:
  'color'  — SIM stand-in: the Gazebo survivors are orange cylinders; mask = orange pixels.
  The real drone runs a person detector on the Hailo-8L instead; it only has to produce the same mask (or
  boxes turned into a mask). Everything after the mask — depth, pose, cell voting — is the real pipeline.

Only frames taken while the drone is not turning are used (the pose that goes with a frame is the latest
belief, a fraction of a second old), and only points near the floor (a survivor lies on it).
"""
import json
import math
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from airmouse.camera_geom import Pinhole, color_rgb, depth_m


def orange_mask(rgb):
    """Gazebo survivor torso: diffuse (0.95, 0.45, 0.10), which the renderer shows as about (225, 161, 80):
    G/R 0.72, B/R 0.35 (measured in a camera frame 2026-11-10; the first thresholds were set from the SDF
    numbers and matched the red pillars instead — rendered G/R 0.37). Also excluded: the yellow pad (G/R 0.95),
    skin-coloured heads (B/R 0.83), grey walls and floor (R ~ G ~ B), blue obstacles and room floors."""
    r, g, b = rgb[:, :, 0].astype(np.int16), rgb[:, :, 1].astype(np.int16), rgb[:, :, 2].astype(np.int16)
    return (r > 120) & (g > 0.55 * r) & (g < 0.85 * r) & (b < 0.50 * r)


class SurvivorDetector(Node):
    def __init__(self):
        super().__init__('survivor_detector')
        P = self.declare_parameter
        self.cam_x = P('cam_x', 0.12).value
        self.cam_z = P('cam_z', 0.0).value
        self.cam_pitch = P('cam_pitch', 0.4363).value
        self.altitude = P('altitude', 1.1).value            # flight height (m): body frame -> height above the floor
        self.max_range = P('max_range', 4.0).value          # ignore masked points farther than this (m)
        self.max_height = P('max_height', 0.6).value        # a lying survivor is below this (m above the floor)
        self.min_points = P('min_points', 25).value         # masked depth points in a cell for one sighting
        self.confirm_frames = P('confirm_frames', 4).value
        self.size = (P('arena_w', 15).value, P('arena_h', 15).value)
        self.pin = None
        self.pin_cov = None           # coarse copy (every 4th pixel) for the floor-coverage map
        # floor coverage: which 0.2 m floor patches the camera has actually looked at (in used frames). The
        # explorer reads it and looks at a cell BEFORE flying into it if the camera has not seen its floor —
        # the camera cannot see the floor under the drone (nearest visible floor is ~1.2 m ahead).
        self.sub = 5
        self.cov = np.zeros((self.size[1] * self.sub, self.size[0] * self.sub), bool)
        self.depth = None             # latest depth image (metres) + wall time
        self.belief = None
        self.steady = False
        self.frames = {}              # cell -> sightings
        self.points = {}              # cell -> masked points seen in total
        self.sumxy = {}               # cell -> [sum x, sum y, n] of masked points (survivor position)
        self.confirmed = []
        self.n_frames = self.n_used = 0
        self.create_subscription(CameraInfo, '/camera/color/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', self.on_depth,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/color/image_raw', self.on_color, qos_profile_sensor_data)
        self.create_subscription(String, '/airmouse/pose_belief', self.on_belief, 10)
        self.pub = self.create_publisher(String, '/airmouse/survivors', 10)
        self.create_timer(1.0, self.publish)
        self.get_logger().info('survivor_detector up (detector: colour mask, sim stand-in for the Hailo person detector)')

    def on_info(self, m):
        if self.pin is None and m.k[0] > 0:
            self.pin = Pinhole(m, self.cam_x, self.cam_z, self.cam_pitch, step=1)
            self.pin_cov = Pinhole(m, self.cam_x, self.cam_z, self.cam_pitch, step=4)

    def on_depth(self, m):
        try:
            self.depth = (depth_m(m), time.time())
        except Exception as e:
            self.get_logger().warn(f'depth frame skipped: {e}', throttle_duration_sec=10.0)

    def on_belief(self, m):
        try:
            g = json.loads(m.data)
        except ValueError:
            return
        p = g.get('pose')
        if not p or g.get('state') != 'EXPLORE':
            return
        if self.belief is not None:
            dyaw = abs(math.atan2(math.sin(p[2] - self.belief[2]), math.cos(p[2] - self.belief[2])))
            self.steady = dyaw < 0.02
        self.belief = (p[0], p[1], p[2], time.time())

    def on_color(self, m):
        self.n_frames += 1
        now = time.time()
        if (self.pin is None or self.depth is None or self.belief is None or not self.steady
                or now - self.depth[1] > 1.0 or now - self.belief[3] > 1.0):
            return
        try:
            self.process(color_rgb(m), self.depth[0])
        except Exception as e:
            self.get_logger().warn(f'colour frame skipped: {e}', throttle_duration_sec=10.0)

    def process(self, rgb, d):
        if rgb.shape[:2] != d.shape:
            return
        self.n_used += 1
        bx, by, yaw, _ = self.belief
        c, s = math.cos(yaw), math.sin(yaw)
        # floor coverage: every low point with a valid depth (floor, or something lying on it) was looked at
        xb, yb, zb = self.pin_cov.body_points(d)
        with np.errstate(invalid='ignore'):
            ok = np.isfinite(xb) & (np.hypot(xb, yb) < self.max_range) & (zb + self.altitude < self.max_height)
        if ok.any():
            fx = np.floor((bx + c * xb[ok] - s * yb[ok]) * self.sub).astype(int)
            fy = np.floor((by + s * xb[ok] + c * yb[ok]) * self.sub).astype(int)
            inside = (fx >= 0) & (fy >= 0) & (fx < self.cov.shape[1]) & (fy < self.cov.shape[0])
            self.cov[fy[inside], fx[inside]] = True
        mask = orange_mask(rgb) & np.isfinite(d)
        if mask.sum() < self.min_points:
            return
        xb, yb, zb = self.pin.body_points(d)
        xb, yb, zb = xb[mask], yb[mask], zb[mask]
        ok = (np.hypot(xb, yb) < self.max_range) & (zb + self.altitude < self.max_height)
        if ok.sum() < self.min_points:
            return
        xb, yb = xb[ok], yb[ok]
        wx, wy = bx + c * xb - s * yb, by + s * xb + c * yb
        ci, cj = np.floor(wx).astype(int), np.floor(wy).astype(int)
        cells, inv, cnt = np.unique(np.stack([ci, cj], axis=1), axis=0, return_inverse=True, return_counts=True)
        inv = inv.reshape(-1)
        for k, (cell, n) in enumerate(zip(map(tuple, cells.tolist()), cnt.tolist())):
            if n < self.min_points or not (0 <= cell[0] < self.size[0] and 0 <= cell[1] < self.size[1]):
                continue
            self.frames[cell] = self.frames.get(cell, 0) + 1
            self.points[cell] = self.points.get(cell, 0) + n
            sx = self.sumxy.setdefault(cell, [0.0, 0.0, 0])
            sel = inv == k
            sx[0] += float(wx[sel].sum()); sx[1] += float(wy[sel].sum()); sx[2] += int(n)

    def groups(self):
        """Touching cells with sightings = one body. Returns [(best cell, frames, x, y)]."""
        cells = [c for c, f in self.frames.items() if f >= 1]
        seen, out = set(), []
        for c in cells:
            if c in seen:
                continue
            grp, todo = [], [c]
            while todo:
                a = todo.pop()
                if a in seen:
                    continue
                seen.add(a); grp.append(a)
                todo += [b for b in cells if b not in seen and abs(b[0] - a[0]) + abs(b[1] - a[1]) == 1]
            best = max(grp, key=lambda g: self.points[g])
            sx = self.sumxy[best]
            out.append((best, max(self.frames[g] for g in grp), sx[0] / sx[2], sx[1] / sx[2]))
        return out

    def publish(self):
        found = []
        for cell, frames, x, y in self.groups():
            if frames < self.confirm_frames:
                continue
            found.append({'cell': list(cell), 'x': round(x, 2), 'y': round(y, 2), 'frames': frames})
            if cell not in self.confirmed:
                # a body lying across an edge: the better-seen cell may change as more frames arrive
                self.confirmed = [c for c in self.confirmed if abs(c[0] - cell[0]) + abs(c[1] - cell[1]) != 1]
                self.confirmed.append(cell)
                self.get_logger().info(f'SURVIVOR in cell {cell} at ({x:.2f}, {y:.2f}) m - seen in {frames} frames '
                                       f'({len(self.confirmed)} found so far)')
        # share of each cell's floor seen so far, one digit per cell (0 = < 10 %, 9 = >= 90 %), row j = 0 first
        w, h = self.size
        frac = self.cov.reshape(h, self.sub, w, self.sub).mean(axis=(1, 3))
        cov = ''.join(str(min(9, int(f * 10))) for f in frac.ravel())
        self.pub.publish(String(data=json.dumps(
            {'survivors': found, 'frames_seen': self.n_frames, 'frames_used': self.n_used, 'coverage': cov})))


def main():
    rclpy.init()
    n = SurvivorDetector()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
