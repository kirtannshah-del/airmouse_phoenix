#!/usr/bin/env python3
"""Why were cells wrong? Lists every wrong edge of a run against the truth file.

  python3 edge_report.py <run folder> <world>.truth.json

For each wrong edge: map value vs truth (WALL / OPEN / UNK = unknown) and how many of the two cells beside it
the drone visited. Unvisited = a COVERAGE problem (could not get there); visited = a SENSING problem.
"""
import collections
import json
import os
import sys

sys.path.insert(0, os.path.expanduser('~/airmouse_ws/src/airmouse'))
from airmouse import grid_tools as gt  # noqa: E402


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return
    run, truth_file = sys.argv[1], sys.argv[2]
    d = json.load(open(os.path.join(run, 'grid.json')))
    t = json.load(open(truth_file))
    W, H = d['size']
    truth = t['walls']
    vis = set(map(tuple, d['visited']))
    name = {gt.WALL: 'WALL', gt.OPEN: 'OPEN', gt.UNKNOWN: 'UNK'}
    cnt = collections.Counter()
    for k in ('h', 'v'):
        for j, (rr, tr) in enumerate(zip(d['walls'][k], truth[k])):
            for i, (r, tv) in enumerate(zip(rr, tr)):
                if r == tv:
                    continue
                a, b = gt.edge_cells(k, j, i)
                nv = (a in vis) + (b in vis)
                kind = f'map {name[r]:4s} truth {name[tv]:4s} visited cells beside it: {nv}'
                cnt[kind] += 1
                print(f'{k} {j:2d} {i:2d}  between {a} and {b}  {kind}')
    print('\nsummary:')
    for k, v in cnt.most_common():
        print(f'{v:4d}  {k}')
    wrong = [tuple(c) for c in d['score']['wrong_cells']]
    print(f'\nwrong cells: {len(wrong)}, of which visited: {sum(c in vis for c in wrong)}; '
          f'unvisited cells: {W * H - len([c for c in vis if 0 <= c[0] < W and 0 <= c[1] < H])}')


if __name__ == '__main__':
    main()
