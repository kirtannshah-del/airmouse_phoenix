"""camera_geom — shared helpers for the forward RGB-D camera (RealSense D435i; simulated in Gazebo).

Image conventions handled here, so the same nodes run on the simulated and the real camera:
  * depth 32FC1 in metres (Gazebo) or 16UC1 in millimetres (realsense2_camera)
  * colour rgb8 / bgr8
Camera mounting (base_link -> camera): on the nose, pitched DOWN by `pitch` rad. Pixel (u right, v down)
with depth d along the optical axis -> point in the LEVEL body frame (x forward, y left, z up).
Roll/pitch of the drone itself is ignored (a few degrees in slow flight: < 0.2 m height error at 2 m).
"""
import numpy as np


def depth_m(msg):
    """sensor_msgs/Image depth -> float32 array (H, W) in metres; invalid = NaN."""
    if msg.encoding in ('32FC1',):
        d = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width].copy()
    elif msg.encoding in ('16UC1', 'mono16'):
        d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
        d = d.astype(np.float32) * 0.001
        d[d == 0] = np.nan
    else:
        raise ValueError(f'depth encoding {msg.encoding} not handled')
    d[~np.isfinite(d)] = np.nan
    return d


def color_rgb(msg):
    """sensor_msgs/Image colour -> uint8 array (H, W, 3) in RGB order."""
    a = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
    a = a.reshape(msg.height, msg.width, 3)
    if msg.encoding == 'bgr8':
        a = a[:, :, ::-1]
    elif msg.encoding != 'rgb8':
        raise ValueError(f'colour encoding {msg.encoding} not handled')
    return a


class Pinhole:
    """Back-projection of depth pixels into the level body frame."""

    def __init__(self, info, cam_x, cam_z, pitch, step=1):
        k = info.k
        self.fx, self.fy, self.cx, self.cy = k[0], k[4], k[2], k[5]
        self.cam_x, self.cam_z = cam_x, cam_z
        self.c, self.s = float(np.cos(pitch)), float(np.sin(pitch))
        self.step = step
        self.size = None

    def body_points(self, d):
        """d: (H, W) metres -> xb, yb, zb arrays for every `step`-th pixel (NaN where depth invalid)."""
        if self.size != d.shape:
            h, w = d.shape
            v, u = np.mgrid[0:h:self.step, 0:w:self.step]
            self.ky = -(u - self.cx) / self.fx          # left  = +y
            self.kz = -(v - self.cy) / self.fy          # up    = +z (camera frame)
            self.size = d.shape
        dd = d[::self.step, ::self.step]
        X, Y, Z = dd, self.ky * dd, self.kz * dd        # camera frame: X optical axis, Y left, Z up
        xb = self.cam_x + X * self.c + Z * self.s
        zb = self.cam_z - X * self.s + Z * self.c
        return xb, Y, zb
