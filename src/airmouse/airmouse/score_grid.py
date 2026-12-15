"""score_grid — grade a mission's grid.json against the maze ground truth, judge-style.

  ros2 run airmouse score_grid ~/airmouse_ws/runs/<run>/grid.json ~/airmouse_ws/sim/worlds/nidar_15x15.truth.json
"""
import json
import sys

from airmouse import grid_tools as gt


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        sys.exit(1)
    res, truth = json.load(open(sys.argv[1])), json.load(open(sys.argv[2]))
    W, H = truth['size']
    sc = gt.score(res['walls'], truth['walls'], W, H)
    print(gt.ascii_map(res['walls'], W, H, {tuple(c): 'v' for c in res.get('visited', []) if c[1] >= 0},
                       truth['entry'][0]))
    print(f'\nGRID SCORE: {sc["cells_correct"]}/{sc["cells_total"]} = {sc["grid_score_pct"]:.1f} %'
          f'   (edges {sc["edge_accuracy_pct"]:.1f} %)   ≈ {220 * sc["grid_score_pct"] / 100:.0f}/220 NIDAR pts')
    if sc['wrong_cells']:
        print('wrong cells:', sc['wrong_cells'])


if __name__ == '__main__':
    main()
