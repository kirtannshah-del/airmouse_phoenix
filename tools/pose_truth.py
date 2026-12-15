#!/usr/bin/env python3
"""SIM ONLY: compare the explorer's position belief with Gazebo's true pose.

  python3 ~/airmouse_ws/tools/pose_truth.py [print_period_s] [out.csv] [world.truth.json]

With the truth file it also tracks the TRUE clearance to every obstacle in it (pillars and the low obstacles
the LiDAR cannot see) and counts how often the rotors would have touched one (centre closer than r + 0.33 m).

Belief: /airmouse/pose_belief (maze_explorer, 10 Hz: 'pose' = arena-frame x, y, yaw, 'snap' = grid-snap
correction, 'phase', 'cell'). Truth: /sim_truth/poses (Gazebo's own model poses, bridged by maze.launch.py;
the arena frame IS the Gazebo world frame). Every belief message is compared with the truth message that
arrived just before it (a few ms apart), written to the CSV, and one line is printed every print_period_s.
At Ctrl-C: mean / 95 % / max error, the same while hovering, and how often the drone believed it was in a
different CELL than it really was (the error that breaks the map).
If /sim_truth/poses is not there (older launch file) it falls back to `gz model -p` once per period.
This is the cross-validation of the localisation: the real drone has no "truth", so it is done here.
"""
import json
import math
import re
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

NUM = r'-?\d+\.?\d*(?:e-?\d+)?'
HOVER = ('MEASURE', 'DECIDE', 'SETTLE', 'NUDGE_LOOK')


def gz_pose(model='airmouse'):
    try:
        out = subprocess.run(['gz', 'model', '-m', model, '-p'], capture_output=True, text=True, timeout=8).stdout
    except Exception:
        return None
    # format:  Pose [ XYZ (m) ] [ RPY (rad) ]:\n  [x y z]\n  [roll pitch yaw]   (both headers on ONE line)
    lines = out.splitlines()
    for i, l in enumerate(lines):
        if 'XYZ' in l and i + 2 < len(lines):
            xyz = [float(v) for v in re.findall(NUM, lines[i + 1])[:3]]
            rpy = [float(v) for v in re.findall(NUM, lines[i + 2])[:3]]
            if len(xyz) == 3 and len(rpy) == 3:
                return xyz[0], xyz[1], rpy[2]
    return None


class PoseTruth(Node):
    def __init__(self, period, out, truth_file=None):
        super().__init__('pose_truth')
        self.period = period
        self.obst = json.load(open(truth_file)).get('obstacles', []) if truth_file else []
        self.obst_min = [float('inf')] * len(self.obst)          # closest true approach (surface) per obstacle
        self.obst_touch, self.in_touch = 0, False
        self.phase_n = {}
        self.truth, self.truth_t, self.prev = None, 0.0, None
        self.speed = 0.0
        self.create_subscription(TFMessage, '/sim_truth/poses', self.on_truth, qos_profile_sensor_data)
        self.create_subscription(String, '/airmouse/pose_belief', self.on_belief, 10)
        self.f = open(out, 'w')
        self.f.write('t,true_x,true_y,true_yaw_deg,bel_x,bel_y,bel_yaw_deg,err_m,err_yaw_deg,'
                     'snap_x,snap_y,snap_yaw_deg,phase,true_speed,cell_ok\n')
        self.errs, self.yerrs, self.herrs, self.cell_bad, self.hcell_bad = [], [], [], 0, 0
        self.t0, self.t_print, self.t_cli = time.time(), 0.0, 0.0

    def on_truth(self, m):
        # ros_gz_bridge drops the entity names (child_frame_id comes out empty) and the stamps: the drone MODEL
        # is the first pose in Gazebo's list (its links follow, relative to it) - checked with `gz topic -e`.
        if not m.transforms:
            return
        named = [t for t in m.transforms if t.child_frame_id == 'airmouse']
        t = named[0] if named else m.transforms[0]
        q, p = t.transform.rotation, t.transform.translation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        now = time.time()
        if self.prev is not None and now > self.prev[0] + 0.2:       # speed per WALL second (sim runs slower)
            self.speed = math.hypot(p.x - self.prev[1], p.y - self.prev[2]) / (now - self.prev[0])
            self.prev = (now, p.x, p.y)
        elif self.prev is None:
            self.prev = (now, p.x, p.y)
        self.truth, self.truth_t = (p.x, p.y, yaw), now

    def on_belief(self, m):
        try:
            g = json.loads(m.data)
        except ValueError:
            return
        if not g.get('pose') or g.get('state') not in ('EXPLORE', 'LAND'):
            return
        now = time.time()
        if now - self.truth_t > 0.3:                 # no bridged truth: slow fallback, once per period
            if now - self.t_cli < self.period:
                return
            self.t_cli = now
            t = gz_pose()
            if t is None:
                return
            self.truth, self.speed = t, float('nan')
        t, b = self.truth, g['pose']
        hover = g.get('phase') in HOVER
        e = math.hypot(b[0] - t[0], b[1] - t[1])
        ey = math.degrees(math.atan2(math.sin(b[2] - t[2]), math.cos(b[2] - t[2])))
        s = g.get('snap', [0, 0, 0])
        tc = (int(math.floor(t[0])), int(math.floor(t[1])))
        bc = (int(math.floor(b[0])), int(math.floor(b[1])))
        # "wrong cell" only counts well inside a cell (crossing an edge a few cm early/late is not an error)
        inside = min(t[0] - tc[0], tc[0] + 1 - t[0], t[1] - tc[1], tc[1] + 1 - t[1]) > 0.2
        ok = (tc == bc) or not inside
        self.errs.append(e)
        self.yerrs.append(abs(ey))
        self.phase_n[g.get('phase')] = self.phase_n.get(g.get('phase'), 0) + 1
        if self.obst:
            ds = [math.hypot(t[0] - o['x'], t[1] - o['y']) - o['r'] for o in self.obst]
            self.obst_min = [min(a, d) for a, d in zip(self.obst_min, ds)]
            near = min(ds) < 0.33                    # rotor reach of the sim iris
            self.obst_touch += 1 if near and not self.in_touch else 0
            self.in_touch = near
        self.cell_bad += 0 if ok else 1
        if hover:
            self.herrs.append(e)
            self.hcell_bad += 0 if ok else 1
        self.f.write(f'{now - self.t0:.1f},{t[0]:.3f},{t[1]:.3f},{math.degrees(t[2]):.2f},{b[0]:.3f},{b[1]:.3f},'
                     f'{math.degrees(b[2]):.2f},{e:.3f},{ey:.2f},{s[1]:.3f},{s[2]:.3f},{math.degrees(s[0]):.2f},'
                     f'{g.get("phase")},{self.speed:.2f},{int(ok)}\n')
        if now - self.t_print >= self.period:
            self.t_print = now
            self.f.flush()
            print(f'{now - self.t0:7.0f}s  true ({t[0]:6.2f},{t[1]:6.2f}) cell {tc}  belief ({b[0]:6.2f},{b[1]:6.2f})'
                  f'  ERROR {e:.2f} m{"" if ok else "  WRONG CELL"}  yaw {ey:+.1f} deg   snap ({s[1]:+.2f},{s[2]:+.2f}) '
                  f'{math.degrees(s[0]):+.1f} deg  {g.get("phase")}', flush=True)

    def summary(self):
        if not self.errs:
            print('no samples'); return
        es = sorted(self.errs)
        print(f'\nposition error over {len(es)} samples: mean {sum(es) / len(es):.2f} m, '
              f'95% {es[int(0.95 * (len(es) - 1))]:.2f} m, max {es[-1]:.2f} m; '
              f'yaw error mean {sum(self.yerrs) / len(self.yerrs):.1f} deg, max {max(self.yerrs):.1f} deg; '
              f'believed the wrong cell in {self.cell_bad} samples ({100.0 * self.cell_bad / len(es):.1f} %)', flush=True)
        if self.herrs:
            hs = sorted(self.herrs)
            print(f'  while hovering ({len(hs)} samples): mean {sum(hs) / len(hs):.2f} m, '
                  f'95% {hs[int(0.95 * (len(hs) - 1))]:.2f} m, max {hs[-1]:.2f} m, wrong cell in {self.hcell_bad}', flush=True)
        tot = sum(self.phase_n.values())
        print('  time by phase: ' + ', '.join(f'{k} {100.0 * v / tot:.0f} %' for k, v in
                                               sorted(self.phase_n.items(), key=lambda kv: -kv[1])), flush=True)
        if self.obst:
            print(f'  TRUE obstacle clearance (surface to drone centre; rotors reach 0.33 m): '
                  f'{self.obst_touch} touches', flush=True)
            for o, d in zip(self.obst, self.obst_min):
                print(f'    {"low obstacle" if o.get("low") else "pillar"} at ({o["x"]}, {o["y"]}): closest {d:.2f} m'
                      f'{"  <-- ROTORS WOULD TOUCH" if d < 0.33 else ""}', flush=True)


def main():
    period = float(sys.argv[1]) if len(sys.argv) > 1 else 5.0
    out = sys.argv[2] if len(sys.argv) > 2 else '/tmp/pose_truth.csv'
    rclpy.init()
    n = PoseTruth(period, out, sys.argv[3] if len(sys.argv) > 3 else None)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, Exception):
        pass
    finally:
        n.summary()
        n.f.close()
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
