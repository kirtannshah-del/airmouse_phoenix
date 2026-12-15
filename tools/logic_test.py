#!/usr/bin/env python3
"""logic_test.py — test maze_explorer's decision logic in seconds, without Gazebo or ArduPilot.

A "teleporting" drone flies the real explorer code; each close-range LiDAR look is answered from the
maze's truth file, flipped at random with probability ERROR_RATE (simulated sensor mistakes). Walls are
physical: if the explorer tries to fly through a real wall, the drone does not move (like the safety
filter), so the stuck / blocked handling is exercised too. The SLAM map is not simulated (map-only
edges stay unknown), so this tests the exploration + decision logic, not SLAM.

usage (workspace sourced):
  python3 ~/airmouse_ws/tools/logic_test.py sim/worlds/nidar_15x15 0.10          # 10 % wrong looks
  python3 ~/airmouse_ws/tools/logic_test.py sim/worlds/maze_6x6 0.0 --seed 3 --debug
  for s in 1 2 3 4 5; do python3 tools/make_maze.py --seed $s --name t$s --out /tmp/mz; \
      python3 tools/logic_test.py /tmp/mz/t$s 0.10 --seed $s; done
"""
import argparse
import json
import math
import os
import random

# This runs a REAL maze_explorer node. Keep it off the sim/drone's ROS network: own domain, this machine
# only — otherwise its velocity commands and mode changes would reach a running mission.
os.environ['ROS_DOMAIN_ID'] = '77'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('world', help='path without extension, e.g. sim/worlds/maze_6x6')
ap.add_argument('error_rate', type=float, nargs='?', default=0.0)
ap.add_argument('--seed', type=int, default=1)
ap.add_argument('--stuck-rate', type=float, default=0.0,
                help='share of OPEN doorways the drone fails to pass on its first 2 attempts (off-centre)')
ap.add_argument('--debug', action='store_true')
args = ap.parse_args()
arena, truthf = args.world + '.arena.json', args.world + '.truth.json'

rclpy.init(args=['--ros-args', '-p', f'arena_file:={arena}', '-p', 'gz_markers:=false',
                 '-p', 'align_grid:=false', '-p', 'output_dir:=/tmp/logic_runs',
                 '--log-level', 'maze_explorer:=warn'])
from airmouse.maze_explorer import MazeExplorer    # noqa: E402
from airmouse import grid_tools as gt              # noqa: E402

random.seed(args.seed)
TW = json.load(open(truthf))['walls']


def truth_edge(a, b):
    k, j, i = gt.edge_key(a, b)
    return TW[k][j][i]


n = MazeExplorer()
clock = [0.0]
pose = [n.pad[0] + 0.5, n.pad[1] + 0.5, math.pi / 2]
n.now = lambda: clock[0]
n.world_pose = lambda: tuple(pose)


def fake_ray(cell, d, p):
    nb = (cell[0] + d[0], cell[1] + d[1])
    if not (n.in_arena(cell) and n.in_arena(nb)):
        t = 0 if {cell, nb} == {n.pad, n.entry} else 1
    else:
        t = truth_edge(cell, nb)
    st = gt.WALL if t == 1 else gt.OPEN
    if random.random() < args.error_rate:
        st = gt.OPEN if st == gt.WALL else gt.WALL
    return st


n.ray_check = fake_ray
n.lookup = lambda x, y: None
n.map, n.scan, n.p0, n.yaw0 = object(), object(), (0, 0), math.pi / 2
n.visited, n.cur = {n.pad}, n.pad
n.state, n.t_explore, n.t_takeoff = 'EXPLORE', 0.0, 0.0
landed = [False]


def set_state(s):
    landed[0] = landed[0] or s == 'LAND'
    n.state = s


n.set_state = set_state
hits = 0
hard_doors = set()            # open doorways that fail the first 2 attempts (drone off-centre)
for kind in ('h', 'v'):
    for j, row in enumerate(TW[kind]):
        for i, v in enumerate(row):
            if v == 0 and random.random() < args.stuck_rate:
                hard_doors.add((kind, j, i))
for step in range(400000):
    if landed[0]:
        break
    clock[0] += 0.1
    n.scan_seq += 1
    if n.phase == 'MOVE':
        t = n.path[0]
        if t != n.cur:
            inside = n.in_arena(t) and n.in_arena(n.cur)
            wall = truth_edge(n.cur, t) == 1 if inside else not ({t, n.cur} == {n.pad, n.entry})
            k = gt.edge_key(n.cur, t)
            if not wall and k in hard_doors:
                # a "hard" doorway (drone off-centre) fails the first 2 tries; it passes on a 3rd re-centred
                # try (corridors flown before, the entrance) or on the final-pass retry of a blocked door
                wall = not (k in n.retried_blocked or n.stuck_count.get(k, 0) >= 2)
            if wall:
                hits += 1
                pose[0], pose[1] = n.cur[0] + 0.5, n.cur[1] + 0.5
                n.explore_step()
                continue
        pose[0], pose[1] = t[0] + 0.5, t[1] + 0.5
    elif n.phase in ('NUDGE', 'NUDGE_LOOK'):
        d = n.nudge[0]
        pose[0], pose[1] = n.cur[0] + 0.5 + 0.25 * d[0], n.cur[1] + 0.5 + 0.25 * d[1]
    else:
        pose[0], pose[1] = n.cur[0] + 0.5, n.cur[1] + 0.5
    n.explore_step()

walls = n.belief_walls(final=True)
sc = gt.score(walls, TW, n.W, n.H)
cells = len([c for c in n.visited if n.in_arena(c)])
print(f'{args.world.split("/")[-1]}  error {args.error_rate:.2f}: landed on pad={landed[0] and n.cur == n.pad}  '
      f'cells {cells}/{n.W * n.H}  moves new {n.n_new} known {n.n_known}  re-checks {n.n_rechecks}  '
      f'blocked {len(n.blocked)}  grid score {sc["grid_score_pct"]:.1f} %  edges {sc["edge_accuracy_pct"]:.1f} %')
if args.debug:
    print(gt.ascii_map(walls, n.W, n.H, {c: 'v' for c in n.visited if n.in_arena(c)}, n.entry[0]))
n.destroy_node()
rclpy.try_shutdown()
