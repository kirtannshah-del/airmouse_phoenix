#!/usr/bin/env python3
"""make_nidar_ref.py - build the world 'nidar_ref' from the OFFICIAL NIDAR rulebook top view (Figure 2).

Put this file in ~/airmouse_ws/tools/ (next to make_maze.py). It reuses make_maze.py for the SDF output, so the
walls, rooms, survivors, launch pad and drone are in exactly the same format as nidar_15x15.

The wall map below was read from Figure 2 of the rulebook (15 x 15 cells of 1 m, walls detected by pixel
thickness). Checked: all 225 cells are reachable from the entry, the six 2x2 rooms have no walls inside, and the
only gap in the outer wall is the entry at the south-west corner (launch area just outside it).
Same orientation as the figure: x = East (figure right), y = North (figure up); no rotation or adaptation.

Usage:  python3 tools/make_nidar_ref.py            # writes sim/worlds/nidar_ref.{sdf,arena.json,truth.json}
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import make_maze as mm                     # noqa: E402

N = 15
# Figure frame: row r = 0..14 counted from the TOP of the figure, column c = 0..14 from the left.
# PV[r][c] = wall on the vertical line left of cell (c, r), c = 0..15 ; PH[r][c] = wall on the horizontal line
# above cell (c, r), r = 0..15.  1 = wall.
PV = [
    "1001000000001001",
    "1010000001111111",
    "1100010010010011",
    "1000110100000011",
    "1001011000101011",
    "1100001001111001",
    "1001001100000101",
    "1110010000100011",
    "1001111001001101",
    "1001110101011101",
    "1000101010010011",
    "1100101001110001",
    "1110010001110111",
    "1011000000001111",
    "1100001000000101",
]
PH = [
    "111111111111111",
    "010111111000000",
    "000111100100100",
    "011100101111110",
    "110001011111000",
    "011010111000000",
    "000011001010011",
    "000100000100100",
    "001100100011010",
    "110001011010001",
    "011000100110010",
    "011111011101110",
    "000000110000010",
    "100111001000000",
    "010011011110000",
    "011111111111111",
]
ROOMS_FIG = [(2, 11), (6, 12), (11, 11), (1, 5), (7, 6), (12, 4)]    # S1..S6: (col0, row0) of each 2x2 room
SURV_FIG = [(2, 11), (7, 13), (11, 12), (2, 5), (7, 6), (13, 5)]     # S1..S6: (col, row)


def build():
    # world frame: x = column, y = N - 1 - row (north is up), cell (i, j) spans [i, i+1] x [j, j+1]
    h = [[int(PH[N - j][i]) for i in range(N)] for j in range(N + 1)]       # h[j][i]: line y=j
    v = [[int(PV[N - 1 - j][i]) for i in range(N + 1)] for j in range(N)]   # v[j][i]: line x=i
    entry = [i for i in range(N) if h[0][i] == 0]
    assert len(entry) == 1, f'expected exactly one entry gap in the south wall, found {entry}'
    ex = entry[0]
    rooms = [[[c0 + dc, (N - 2 - r0) + dr] for dr in (0, 1) for dc in (0, 1)] for c0, r0 in ROOMS_FIG]
    surv = []
    for k, (c, r) in enumerate(SURV_FIG):
        x0, y0 = ROOMS_FIG[k][0], N - 2 - ROOMS_FIG[k][1]
        cx, cy = c + 0.5, (N - 1 - r) + 0.5
        yaw = math.atan2((y0 + 1.0) - cy, (x0 + 1.0) - cx)
        surv.append({'cell': [c, N - 1 - r], 'x': cx, 'y': cy, 'yaw': yaw, 'room': k})
    return {'size': [N, N], 'cell': 1.0, 'entry': [ex, 0], 'pad': [ex, -1],
            'walls': {'h': h, 'v': v}, 'rooms': rooms, 'survivors': surv, 'seed': 0, 'obstacles': []}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--name', default='nidar_ref')
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'sim', 'worlds'))
    a = ap.parse_args()
    m = build()
    os.makedirs(a.out, exist_ok=True)
    base = os.path.join(os.path.abspath(a.out), a.name)
    with open(base + '.sdf', 'w') as f:
        f.write(mm.world_sdf(m, a.name))
    with open(base + '.truth.json', 'w') as f:
        json.dump(m, f)
    arena = {k: m[k] for k in ('size', 'cell', 'entry', 'pad')}
    arena['wall_thickness'] = mm.WALL_T
    arena['start_world'] = [m['entry'][0] + 0.5, -0.5]
    arena['start_yaw_world'] = math.pi / 2
    with open(base + '.arena.json', 'w') as f:
        json.dump(arena, f, indent=1)
    print(mm.ascii_map(m))
    print(f'\nsize={m["size"]} entry={m["entry"]} rooms={len(m["rooms"])} survivors={len(m["survivors"])} '
          f'wall boxes={len(mm.wall_segments(m))}')
    print(f'wrote {base}.sdf / .arena.json / .truth.json')


if __name__ == '__main__':
    main()
