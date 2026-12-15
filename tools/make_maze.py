#!/usr/bin/env python3
"""make_maze.py — generate a NIDAR AirMouse-style arena for Gazebo (CLAUDE.md §1, §9).

Arena rules mirrored from Rulebook v2.1 Annexure 2:
  * <= 15 m x 15 m, modular 1 m grid, corridors >= 1 m, standard rooms 2 m x 2 m
  * 8 ft (2.44 m) walls, one entry/exit point, launch pad outside the entry
  * up to 6 survivors, each in a different room

Outputs (in sim/worlds/):
  <name>.sdf          Gazebo world (walls, rooms, survivors, launch pad, drone)
  <name>.arena.json   what the team KNOWS before flight: size, entry, pad, start pose
  <name>.truth.json   ground truth walls/rooms/survivors — ONLY for scoring after the run

Wall format (shared with airmouse.grid_tools):
  h[j][i]  wall on horizontal line y=j, between cell (i,j-1) and (i,j)   j=0..H, i=0..W-1
  v[j][i]  wall on vertical   line x=i, between cell (i-1,j) and (i,j)   j=0..H-1, i=0..W
  1 = wall, 0 = open.  World frame: x = East, y = North, cell (i,j) spans [i,i+1] x [j,j+1].

Usage:
  python3 tools/make_maze.py                                  # 15x15, 6 rooms, 6 survivors
  python3 tools/make_maze.py --size 6 --rooms 2 --survivors 2 --name maze_6x6 --seed 3
"""
import argparse
import json
import math
import os
import random

WALL_H = 2.44      # 8 ft
WALL_T = 0.02      # wall thickness (m), set by --wall-thickness. Thin panels on the 1 m grid: the rulebook
                   # (8.22) requires >= 1 m clear corridor width; 0.10 m walls left only 0.90 m clear.


def generate(W, H, n_rooms, n_surv, seed, loop_p, entry_col):
    rng = random.Random(seed)
    if entry_col is None:
        entry_col = W // 2

    # ---- rooms: 2x2 blocks, at least one corridor cell between rooms, away from the entry
    rooms, taken = [], set()
    for _ in range(5000):
        if len(rooms) >= n_rooms:
            break
        i, j = rng.randrange(0, W - 1), rng.randrange(0, H - 1)
        cells = [(i, j), (i + 1, j), (i, j + 1), (i + 1, j + 1)]
        halo = {(a + da, b + db) for a, b in cells for da in (-1, 0, 1) for db in (-1, 0, 1)}
        if halo & taken:
            continue
        if any(abs(a - entry_col) <= 1 and b <= 1 for a, b in cells):
            continue
        rooms.append(cells)
        taken.update(cells)
    room_of = {c: k for k, cells in enumerate(rooms) for c in cells}

    # ---- walls: start fully closed
    h = [[1] * W for _ in range(H + 1)]
    v = [[1] * (W + 1) for _ in range(H)]

    def set_edge(a, b, val):
        (ai, aj), (bi, bj) = a, b
        if ai == bi:                       # vertical neighbours -> horizontal wall
            h[max(aj, bj)][ai] = val
        else:                              # horizontal neighbours -> vertical wall
            v[aj][max(ai, bi)] = val

    def edge(a, b):
        (ai, aj), (bi, bj) = a, b
        return h[max(aj, bj)][ai] if ai == bi else v[aj][max(ai, bi)]

    parent = {(i, j): (i, j) for i in range(W) for j in range(H)}

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a, b):
        parent[find(a)] = find(b)

    # room interiors are open
    for cells in rooms:
        for a in cells:
            for b in cells:
                if a < b and abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1:
                    set_edge(a, b, 0)
                    union(a, b)

    edges = [((i, j), (i + 1, j)) for i in range(W - 1) for j in range(H)] + \
            [((i, j), (i, j + 1)) for i in range(W) for j in range(H - 1)]
    rng.shuffle(edges)
    doors = [0] * len(rooms)

    def crosses_room(a, b):
        ra, rb = room_of.get(a), room_of.get(b)
        return [r for r in (ra, rb) if r is not None and ra != rb]

    # randomized Kruskal (perfect maze), rooms get 1 door in the first pass
    for a, b in edges:
        if find(a) == find(b):
            continue
        rs = crosses_room(a, b)
        if any(doors[r] >= 1 for r in rs):
            continue
        set_edge(a, b, 0)
        union(a, b)
        for r in rs:
            doors[r] += 1
    # connectivity repair (may give a room a 2nd door)
    for a, b in edges:
        if find(a) != find(b):
            set_edge(a, b, 0)
            union(a, b)
            for r in crosses_room(a, b):
                doors[r] += 1
    # a few loops between corridor cells (real buildings are not perfect mazes)
    for a, b in edges:
        if a not in room_of and b not in room_of and edge(a, b) == 1 and rng.random() < loop_p:
            set_edge(a, b, 0)

    h[0][entry_col] = 0                    # entry/exit opening in the south wall

    # ---- survivors: one per room (different rooms), lying near a cell centre
    survivors = []
    order = list(range(len(rooms)))
    rng.shuffle(order)
    for k in order[:n_surv]:
        cells = rooms[k]
        c = rng.choice(cells)
        rc = (min(x for x, _ in cells) + 1.0, min(y for _, y in cells) + 1.0)   # room centre
        cx, cy = c[0] + 0.5, c[1] + 0.5
        yaw = math.atan2(rc[1] - cy, rc[0] - cx)                               # lie toward room centre
        survivors.append({'cell': list(c), 'x': cx, 'y': cy, 'yaw': yaw, 'room': k})

    return {
        'size': [W, H], 'cell': 1.0, 'entry': [entry_col, 0], 'pad': [entry_col, -1],
        'walls': {'h': h, 'v': v},
        'rooms': [[list(c) for c in cells] for cells in rooms],
        'survivors': survivors, 'seed': seed, 'obstacles': [],
    }


def add_obstacles(m, n, seed):
    """Pillars (r 0.10 m, 1.8 m tall: cuts the LiDAR plane, below the net) inside rooms, each standing on
    the middle of one of the room's INTERNAL cell edges - right in the flight path between two room cells,
    so the drone must slide around it. Not walls: the judged wall map does not change.
    (Not in 1 m corridors: a 0.64 m-wide sim iris could not pass a pillar there anyway.)"""
    rng = random.Random(seed + 1000)              # separate stream: layout and survivors stay the same
    order = list(range(len(m['rooms'])))
    rng.shuffle(order)
    for k in order[:n]:
        cells = m['rooms'][k]
        x0, y0 = min(c[0] for c in cells), min(c[1] for c in cells)
        # internal edges of a 2x2 room: midpoints (x0+1, y0+0.5), (x0+1, y0+1.5), (x0+0.5, y0+1), (x0+1.5, y0+1)
        x, y = rng.choice([(x0 + 1, y0 + 0.5), (x0 + 1, y0 + 1.5), (x0 + 0.5, y0 + 1), (x0 + 1.5, y0 + 1)])
        m['obstacles'].append({'x': x, 'y': y, 'r': 0.10, 'h': 1.8, 'room': k})
    return m


def add_low_obstacles(m, n, seed):
    """LOW obstacles (r 0.12 m, 1.25 m tall): they end below the 2D LiDAR's scan plane (1.40 m when flying at
    1.1 m) but reach the airframe and legs, so only the depth camera can see them. One per room, on an internal
    cell edge of the room that has no pillar on it."""
    rng = random.Random(seed + 2000)
    order = list(range(len(m['rooms'])))
    rng.shuffle(order)
    # rooms WITHOUT a pillar first: a pillar and a low obstacle on opposite edges of one 2x2 room leave a
    # 0.78 m gate between them - too tight for the 0.68 m-wide sim iris (6x6 test 2026-11-10: edge given up)
    has_pillar = {o['room'] for o in m['obstacles']}
    order.sort(key=lambda k: k in has_pillar)
    for k in order[:n]:
        cells = m['rooms'][k]
        x0, y0 = min(c[0] for c in cells), min(c[1] for c in cells)
        spots = [(x0 + 1, y0 + 0.5), (x0 + 1, y0 + 1.5), (x0 + 0.5, y0 + 1), (x0 + 1.5, y0 + 1)]
        taken = [(o['x'], o['y']) for o in m['obstacles']]
        # a room that already has a pillar gets the low obstacle on the OPPOSITE internal edge (1 m away), so the
        # slide around one (0.44 m towards the room centre) never runs into the other (0.56 m away)
        opp = {spots[0]: spots[1], spots[1]: spots[0], spots[2]: spots[3], spots[3]: spots[2]}
        mine = [q for q in spots if q in taken]
        x, y = opp[mine[0]] if mine else rng.choice(spots)
        m['obstacles'].append({'x': x, 'y': y, 'r': 0.12, 'h': 1.25, 'room': k, 'low': True})
    return m


# ------------------------------------------------------------------ SDF
def _box(name, x, y, z, sx, sy, sz, rgba, yaw=0.0, collide=True):
    mat = f'<ambient>{rgba}</ambient><diffuse>{rgba}</diffuse>'
    col = (f'<collision name="{name}_c"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
           f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>'
           if collide else '')
    return (f'{col}<visual name="{name}_v"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
            f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
            f'<material>{mat}</material></visual>')


def wall_segments(m):
    """Merge collinear wall edges into long boxes (fewer objects -> faster sim)."""
    W, H = m['size']
    h, v = m['walls']['h'], m['walls']['v']
    segs = []
    for j in range(H + 1):
        i = 0
        while i < W:
            if h[j][i]:
                s = i
                while i < W and h[j][i]:
                    i += 1
                segs.append(((s + i) / 2.0, float(j), (i - s) + WALL_T, WALL_T))
            else:
                i += 1
    for i in range(W + 1):
        j = 0
        while j < H:
            if v[j][i]:
                s = j
                while j < H and v[j][i]:
                    j += 1
                segs.append((float(i), (s + j) / 2.0, WALL_T, (j - s) + WALL_T))
            else:
                j += 1
    return segs


def world_sdf(m, name):
    W, H = m['size']
    ex = m['entry'][0]
    pad_x, pad_y = ex + 0.5, -0.5
    walls = ''.join(_box(f'w{k}', x, y, WALL_H / 2, sx, sy, WALL_H, '0.78 0.76 0.72 1')
                    for k, (x, y, sx, sy) in enumerate(wall_segments(m)))
    rooms = ''.join(_box(f'room{k}', min(c[0] for c in cells) + 1.0, min(c[1] for c in cells) + 1.0,
                         0.002, 1.96, 1.96, 0.004, '0.55 0.65 0.85 1', collide=False)
                    for k, cells in enumerate(m['rooms']))
    survivors = ''
    for k, s in enumerate(m['survivors']):
        hx, hy = s['x'] + 0.55 * math.cos(s['yaw']), s['y'] + 0.55 * math.sin(s['yaw'])
        survivors += f'''
    <model name="survivor_{k}">
      <static>true</static>
      <link name="body">
        <visual name="torso"><pose>{s['x']:.3f} {s['y']:.3f} 0.15 0 1.5708 {s['yaw']:.4f}</pose>
          <geometry><cylinder><radius>0.15</radius><length>0.95</length></cylinder></geometry>
          <material><ambient>0.95 0.45 0.1 1</ambient><diffuse>0.95 0.45 0.1 1</diffuse></material></visual>
        <visual name="head"><pose>{hx:.3f} {hy:.3f} 0.13 0 0 0</pose>
          <geometry><sphere><radius>0.12</radius></sphere></geometry>
          <material><ambient>0.9 0.75 0.6 1</ambient><diffuse>0.9 0.75 0.6 1</diffuse></material></visual>
      </link>
    </model>'''
    for k, o in enumerate(m.get('obstacles', [])):
        survivors += f'''
    <model name="obstacle_{k}">
      <static>true</static>
      <pose>{o['x']:.3f} {o['y']:.3f} {o['h'] / 2:.3f} 0 0 0</pose>
      <link name="l">
        <collision name="c"><geometry><cylinder><radius>{o['r']}</radius><length>{o['h']}</length></cylinder></geometry></collision>
        <visual name="v"><geometry><cylinder><radius>{o['r']}</radius><length>{o['h']}</length></cylinder></geometry>
          <material><ambient>{'0.1 0.2 0.7 1' if o.get('low') else '0.85 0.1 0.1 1'}</ambient><diffuse>{'0.1 0.2 0.7 1' if o.get('low') else '0.85 0.1 0.1 1'}</diffuse></material></visual>
      </link>
    </model>'''
    return f'''<?xml version="1.0" ?>
<!-- Generated by tools/make_maze.py (seed {m['seed']}). {W} x {H} m NIDAR AirMouse-style arena. -->
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="ignore">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <!-- ogre2. Under WSL its GPU LiDAR leaks ~55 MB/min through the GPU driver (segfault at ~520 s sim
           time): maze.launch.py therefore runs the Gazebo SERVER with software GL (LIBGL_ALWAYS_SOFTWARE=1),
           which is leak-free. (ogre 1.x stopped the leak but its GPU LiDAR returned no ranges.) -->
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.9 0.9 0.9 1</ambient>
      <background>0.75 0.8 0.85 1</background>
      <grid>false</grid>
    </scene>
    <spherical_coordinates>
      <latitude_deg>-35.363262</latitude_deg>
      <longitude_deg>149.165237</longitude_deg>
      <elevation>584</elevation>
      <heading_deg>0</heading_deg>
      <surface_model>EARTH_WGS84</surface_model>
    </spherical_coordinates>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>60 60</size></plane></geometry>
          <material><ambient>0.35 0.37 0.35 1</ambient><diffuse>0.35 0.37 0.35 1</diffuse></material></visual>
      </link>
    </model>

    <model name="arena">
      <static>true</static>
      <link name="link">
        {_box('floor', W / 2, H / 2, 0.001, W, H, 0.002, '0.62 0.62 0.60 1', collide=False)}
        {rooms}
        {_box('pad', pad_x, pad_y, 0.003, 0.61, 0.61, 0.006, '0.95 0.85 0.1 1', collide=False)}
        {walls}
      </link>
    </model>
{survivors}
    <include>
      <uri>model://airmouse_iris</uri>
      <name>airmouse</name>
      <pose degrees="true">{pad_x} {pad_y} 0.195 0 0 90</pose>
    </include>
  </world>
</sdf>
'''


def ascii_map(m):
    from_cells = {tuple(s['cell']) for s in m['survivors']}
    W, H = m['size']
    h, v = m['walls']['h'], m['walls']['v']
    out = []
    for j in range(H, -1, -1):
        out.append('+' + '+'.join('---' if h[j][i] else '   ' for i in range(W)) + '+')
        if j > 0:
            r = j - 1
            row = ''
            for i in range(W + 1):
                row += '|' if v[r][i] else ' '
                if i < W:
                    row += ' S ' if (i, r) in from_cells else '   '
            out.append(row)
    ex = m['entry'][0]
    out.append(' ' * (4 * ex + 1) + ' P   <- launch pad / entry')
    return '\n'.join(out)


def main():
    global WALL_T
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--size', type=int, default=15, help='arena cells per side (<=15)')
    ap.add_argument('--rooms', type=int, default=6)
    ap.add_argument('--survivors', type=int, default=6)
    ap.add_argument('--seed', type=int, default=27)
    ap.add_argument('--loops', type=float, default=0.08, help='probability of extra corridor openings')
    ap.add_argument('--entry-col', type=int, default=None)
    ap.add_argument('--name', default=None)
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sim', 'worlds'))
    ap.add_argument('--obstacles', type=int, default=0,
                    help='pillars inside rooms, in the flight path (sliding-window avoidance test)')
    ap.add_argument('--low-obstacles', type=int, default=0,
                    help='obstacles 1.25 m tall inside rooms: BELOW the LiDAR plane, only the depth camera sees them')
    ap.add_argument('--wall-thickness', type=float, default=WALL_T,
                    help='wall panel thickness in m (default 0.02 -> 0.98 m clear corridors)')
    a = ap.parse_args()
    if a.size > 15:
        ap.error('NIDAR arena is at most 15 x 15 m')
    WALL_T = a.wall_thickness
    name = a.name or f'nidar_{a.size}x{a.size}'
    m = generate(a.size, a.size, a.rooms, min(a.survivors, a.rooms), a.seed, a.loops, a.entry_col)
    add_obstacles(m, min(a.obstacles, len(m['rooms'])), a.seed)
    add_low_obstacles(m, min(a.low_obstacles, len(m['rooms'])), a.seed)
    os.makedirs(a.out, exist_ok=True)
    base = os.path.join(os.path.abspath(a.out), name)
    with open(base + '.sdf', 'w') as f:
        f.write(world_sdf(m, name))
    with open(base + '.truth.json', 'w') as f:
        json.dump(m, f)
    arena = {k: m[k] for k in ('size', 'cell', 'entry', 'pad')}
    arena['wall_thickness'] = WALL_T
    arena['start_world'] = [m['entry'][0] + 0.5, -0.5]
    arena['start_yaw_world'] = math.pi / 2           # drone faces +y (north) into the arena
    with open(base + '.arena.json', 'w') as f:
        json.dump(arena, f, indent=1)
    print(ascii_map(m))
    print(f'\nrooms={len(m["rooms"])} survivors={len(m["survivors"])} obstacles={len(m["obstacles"])} '
          f'wall boxes={len(wall_segments(m))}')
    for o in m['obstacles']:
        print(f'  {"LOW obstacle" if o.get("low") else "pillar"} at ({o["x"]}, {o["y"]}) r {o["r"]} m, '
              f'{o["h"]} m tall (room {o["room"]})')
    print(f'wrote {base}.sdf / .arena.json / .truth.json')


if __name__ == '__main__':
    main()
