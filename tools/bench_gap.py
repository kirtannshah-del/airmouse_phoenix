"""Time the sliding-window gap finder exactly as maze_explorer runs it (same code path), on a realistic scan:
a 1 m corridor/doorway or a 2 m room with a 0.2 m pillar ahead. RPLIDAR C1 ~ 500 points per scan.
  python3 ~/airmouse_ws/tools/bench_gap.py                 # Python timings
  g++ -O2 -std=c++17 ~/airmouse_ws/tools/gap_bench.cpp -o /tmp/gap_bench && /tmp/gap_bench   # C++ timings"""
import math
import os
import sys
import time
import types

sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else
                os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'airmouse'))
from airmouse.maze_explorer import MazeExplorer       # noqa: E402


def make_scan(n, scene):
    """Synthetic scan from a drone at (0,0) facing +x. Walls at y=+-0.49 (corridor) or y=-0.49/+1.49 (room),
    a far wall at x=3, and optionally a pillar r=0.1 at (0.5, 0)."""
    ranges = []
    for k in range(n):
        a = -math.pi + k * 2 * math.pi / n
        c, s = math.cos(a), math.sin(a)
        best = 12.0
        walls_y = (0.49, -0.49) if scene != 'room' else (1.49, -0.49)
        for wy in walls_y:
            if s * wy > 0:
                best = min(best, wy / s)
        if c > 0:
            best = min(best, 3.0 / c)
        if scene in ('room', 'pillar'):
            # ray-circle intersection with pillar at (0.5, 0)
            b = -2 * (0.5 * c)
            cc = 0.25 - 0.01
            disc = b * b - 4 * cc
            if disc >= 0:
                t = (-b - math.sqrt(disc)) / 2
                if t > 0:
                    best = min(best, t)
        ranges.append(best)
    return types.SimpleNamespace(ranges=ranges, angle_min=-math.pi, angle_increment=2 * math.pi / n,
                                 header=types.SimpleNamespace(frame_id='laser_link'))


class Fake:                                           # just enough of MazeExplorer for these methods
    gap_half_width, gap_max_offset, ray_half_deg = 0.34, 0.5, 8.0
    scan_seq = 0
    laser_yaw = lambda self, f: 0.0
    scan_points = MazeExplorer.scan_points
    gap_offset = MazeExplorer.gap_offset
    ray_range = MazeExplorer.ray_range
    ray_check = MazeExplorer.ray_check
    wall_centering = MazeExplorer.wall_centering
    face = 0.49


f = Fake()
pose = (0.0, 0.0, 0.0)
for n in (360, 500, 1000):
    for scene in ('corridor', 'room'):
        f.scan = make_scan(n, scene)
        reps = 200
        # full cost per scan: convert points (once per scan) + gap search
        t0 = time.perf_counter()
        for i in range(reps):
            f.scan_seq += 1                            # new scan -> points recomputed
            g = f.gap_offset(pose, (1, 0), (0, 1), 1.2, 0.0)
        t_gap = (time.perf_counter() - t0) / reps * 1e3
        t0 = time.perf_counter()
        for i in range(reps):
            f.wall_centering(pose, (0, 1))
        t_cen = (time.perf_counter() - t0) / reps * 1e3
        t0 = time.perf_counter()
        for i in range(reps // 4):
            for d in ((0, 1), (1, 0), (0, -1), (-1, 0)):
                f.ray_check((0, 0), d, (0.5, 0.5, 0.0))
        t_ray = (time.perf_counter() - t0) / (reps // 4) * 1e3
        print(f'{n:5d} pts  {scene:8s}: sliding window {t_gap:6.2f} ms (result {g}) | wall-centering '
              f'{t_cen:5.2f} ms | 4-edge 3-ray look {t_ray:5.2f} ms')
