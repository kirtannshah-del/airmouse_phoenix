"""grid_tools — 1 m cell-grid helpers shared by maze_explorer and score_grid.

Wall format (same as tools/make_maze.py):
  h[j][i]  wall on horizontal line y=j between cell (i,j-1) and (i,j)   j=0..H, i=0..W-1
  v[j][i]  wall on vertical   line x=i between cell (i-1,j) and (i,j)   j=0..H-1, i=0..W
  values: 1 wall, 0 open, -1 unknown.  World/arena frame: x East, y North, metres.

Contents
  edge_evidence / classify_edge  — read one cell edge from the SLAM occupancy map (coverage test)
  classify_all                   — every edge of the arena
  fit_grid                       — align the 1 m grid to the walls in the map (small shift + rotation)
  astar                          — shortest path between cells over passable edges
  score, ascii_map, cell_edges   — reporting
"""
import heapq
import math

WALL, OPEN, UNKNOWN = 1, 0, -1


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def edge_key(a, b):
    """('h', j, i) or ('v', j, i) for the boundary between adjacent cells a and b."""
    (ai, aj), (bi, bj) = a, b
    if ai == bi:
        return 'h', max(aj, bj), ai
    return 'v', aj, max(ai, bi)


def edge_cells(kind, j, i):
    """The two cells on either side of edge (kind, j, i)."""
    if kind == 'h':
        return (i, j - 1), (i, j)
    return (i - 1, j), (i, j)


# ------------------------------------------------------------------ map -> edge
def edge_evidence(lookup, a, b, half_len=0.30, band=0.15, step=0.05, occ_thresh=50, free_thresh=25):
    """How much of the boundary between cells a and b looks like a wall in the occupancy map.

    Walks along the boundary (stopping half_len from its middle, i.e. leaving 0.2 m at each corner where
    crossing walls meet). At each along-position it looks ACROSS the boundary within +-band (the map may be
    a few cm off the true grid line):
      occupied position = any occupied pixel across;   free position = all seen pixels free (>= 3 seen).
    Returns (wall_frac, free_frac) = share of along-positions that are occupied / free.
    A real wall covers ~100 % of the positions; the end of a crossing wall or a stray pixel covers 1-2.
    """
    (ai, aj), (bi, bj) = a, b
    dx, dy = bi - ai, bj - aj
    mx, my = (ai + bi) / 2.0 + 0.5, (aj + bj) / 2.0 + 0.5      # boundary midpoint
    tx, ty = abs(dy), abs(dx)                                   # along the boundary
    n_across = int(round(band / step))
    occ_pos = free_pos = total = 0
    k_along = int(round(half_len / step))
    for ka in range(-k_along, k_along + 1):
        s = ka * step
        occ = seen = free = 0
        for kn in range(-n_across, n_across + 1):
            n = kn * step
            v = lookup(mx + s * tx + n * dx, my + s * ty + n * dy)
            if v is None or v < 0:
                continue
            seen += 1
            if v >= occ_thresh:
                occ += 1
            elif v <= free_thresh:
                free += 1
        total += 1
        if occ:
            occ_pos += 1
        elif seen >= 3 and free == seen:
            free_pos += 1
    return occ_pos / total, free_pos / total


def classify_edge(lookup, a, b, force=False):
    """WALL if occupied along >= 50 % of the edge, OPEN if clearly free along >= 60 % and occupied <= 15 %.
    force=True (final map): decide whenever there is any evidence (wall >= 35 %, else open if free >= 30 %)."""
    wf, ff = edge_evidence(lookup, a, b)
    if wf >= 0.5:
        return WALL
    if ff >= 0.6 and wf <= 0.15:
        return OPEN
    if force:
        if wf >= 0.35:
            return WALL
        if ff >= 0.3:
            return OPEN
    return UNKNOWN


def empty_walls(W, H, val=UNKNOWN):
    return {'h': [[val] * W for _ in range(H + 1)], 'v': [[val] * (W + 1) for _ in range(H)]}


def classify_all(lookup, W, H, force=False):
    """Classify every cell boundary in the W x H arena (incl. the perimeter)."""
    walls = empty_walls(W, H)
    for j in range(H + 1):
        for i in range(W):
            walls['h'][j][i] = classify_edge(lookup, (i, j - 1), (i, j), force)
    for j in range(H):
        for i in range(W + 1):
            walls['v'][j][i] = classify_edge(lookup, (i - 1, j), (i, j), force)
    return walls


# ------------------------------------------------------------------ grid alignment
def fit_grid(xs, ys, pivot, max_rot_deg=3.0, rot_step_deg=0.25, max_shift=0.30):
    """Find the small rotation (about pivot) + shift that puts mapped wall pixels onto integer grid lines.

    xs, ys: numpy arrays of occupied-pixel positions in the (uncorrected) arena frame.
    Arena walls lie on x = integer or y = integer, so after the right correction the fractional parts of
    x (for vertical walls) and of y (for horizontal walls) pile up at 0. Returns (rot, dx, dy, quality)
    to apply as  p' = pivot + R(rot)(p - pivot) + (dx, dy),  or None if the map gives no clear answer.
    """
    import numpy as np
    if len(xs) < 150:
        return None
    px, py = pivot
    best = None
    bins = 50                                                # 2 cm bins over one cell
    for rot in np.deg2rad(np.arange(-max_rot_deg, max_rot_deg + 1e-9, rot_step_deg)):
        c, s = math.cos(rot), math.sin(rot)
        x = px + c * (xs - px) - s * (ys - py)
        y = py + s * (xs - px) + c * (ys - py)
        res = []
        for v in (x, y):
            f = v - np.round(v)                              # -0.5 .. 0.5
            h = np.histogram(f, bins=bins, range=(-0.5, 0.5))[0].astype(float)
            hs = sum(np.roll(h, k) for k in (-2, -1, 0, 1, 2))   # +-5 cm window = wall thickness
            i = int(np.argmax(hs))
            centre = -0.5 + (i + 0.5) / bins
            res.append((hs[i], centre, hs.mean()))
        score = res[0][0] + res[1][0]
        if best is None or score > best[0]:
            best = (score, float(rot), -res[0][1], -res[1][1], min(res[0][0] / max(res[0][2], 1e-9),
                                                                   res[1][0] / max(res[1][2], 1e-9)))
    _, rot, dx, dy, quality = best
    if abs(dx) > max_shift or abs(dy) > max_shift or quality < 2.5:
        return None
    return rot, dx, dy, quality


def snap_fit(xs, ys, pivot, max_rot_deg=2.0, rot_step_deg=0.25, max_shift=0.25, min_ratio=3.0):
    """Like fit_grid, but each axis is judged on its own: in a straight corridor the scan only shows walls
    along it, which fixes the sideways offset but says nothing about the forward one. Returns
    (rot, dx, dy) with dx / dy = None when that direction has no clear wall evidence; None if neither."""
    import numpy as np
    if len(xs) < 60:
        return None
    px, py = pivot
    best = None
    bins = 50
    for rot in np.deg2rad(np.arange(-max_rot_deg, max_rot_deg + 1e-9, rot_step_deg)):
        c, s = math.cos(rot), math.sin(rot)
        x = px + c * (xs - px) - s * (ys - py)
        y = py + s * (xs - px) + c * (ys - py)
        res = []
        for v in (x, y):
            f = v - np.round(v)
            h = np.histogram(f, bins=bins, range=(-0.5, 0.5))[0].astype(float)
            hs = sum(np.roll(h, k) for k in (-2, -1, 0, 1, 2))
            i = int(np.argmax(hs))
            res.append((hs[i] / max(hs.mean(), 1e-9), -(-0.5 + (i + 0.5) / bins)))
        score = res[0][0] + res[1][0]
        if best is None or score > best[0]:
            best = (score, float(rot), res)
    _, rot, ((qx, dx), (qy, dy)) = best
    dx = dx if qx >= min_ratio and abs(dx) <= max_shift else None
    dy = dy if qy >= min_ratio and abs(dy) <= max_shift else None
    if dx is None and dy is None:
        return None
    return rot, dx, dy


# ------------------------------------------------------------------ path planning
def astar(start, goal, passable, max_nodes=5000):
    """A* over the 4-connected cell grid. passable(a, b) -> True if the move a->b is allowed.
    Manhattan distance heuristic (admissible: every move is 1 m). Returns [start, ..., goal] or None."""
    if start == goal:
        return [start]
    h = lambda c: abs(c[0] - goal[0]) + abs(c[1] - goal[1])
    openq = [(h(start), 0, start)]
    came, g = {start: None}, {start: 0}
    n = 0
    while openq and n < max_nodes:
        _, gc, cur = heapq.heappop(openq)
        if cur == goal:
            path = [cur]
            while came[path[-1]] is not None:
                path.append(came[path[-1]])
            return path[::-1]
        if gc > g[cur]:
            continue
        n += 1
        for dx, dy in ((0, 1), (1, 0), (0, -1), (-1, 0)):
            nb = (cur[0] + dx, cur[1] + dy)
            if not passable(cur, nb):
                continue
            ng = gc + 1
            if ng < g.get(nb, 1e9):
                g[nb], came[nb] = ng, cur
                heapq.heappush(openq, (ng + h(nb), ng, nb))
    return None


# ------------------------------------------------------------------ reporting
def cell_edges(walls, i, j):
    h, v = walls['h'], walls['v']
    return {'N': h[j + 1][i], 'E': v[j][i + 1], 'S': h[j][i], 'W': v[j][i]}


def score(result_walls, truth_walls, W, H):
    """Judge-style: a cell scores only if all 4 of its edges match the reference."""
    cells_ok = edges_ok = edges_total = 0
    wrong = []
    for j in range(H):
        for i in range(W):
            r, t = cell_edges(result_walls, i, j), cell_edges(truth_walls, i, j)
            ok = all(r[k] == t[k] for k in 'NESW')
            cells_ok += ok
            if not ok:
                wrong.append((i, j))
    for key in ('h', 'v'):
        for rr, tr in zip(result_walls[key], truth_walls[key]):
            for r, t in zip(rr, tr):
                edges_total += 1
                edges_ok += (r == t)
    n = W * H
    return {'cells_correct': cells_ok, 'cells_total': n, 'grid_score_pct': 100.0 * cells_ok / n,
            'edges_correct': edges_ok, 'edges_total': edges_total,
            'edge_accuracy_pct': 100.0 * edges_ok / edges_total, 'wrong_cells': wrong}


def ascii_map(walls, W, H, marks=None, entry_col=None):
    """Text drawing. marks: {(i,j): 'S'} etc. Unknown walls drawn as '?'."""
    marks = marks or {}
    h, v = walls['h'], walls['v']
    sym_h = {WALL: '---', OPEN: '   ', UNKNOWN: ' ? '}
    sym_v = {WALL: '|', OPEN: ' ', UNKNOWN: '?'}
    out = []
    for j in range(H, -1, -1):
        out.append('+' + '+'.join(sym_h[h[j][i]] for i in range(W)) + '+')
        if j > 0:
            r = j - 1
            row = ''
            for i in range(W + 1):
                row += sym_v[v[r][i]]
                if i < W:
                    row += f' {marks.get((i, r), " ")} '
            out.append(row)
    if entry_col is not None:
        out.append(' ' * (4 * entry_col + 1) + ' P   <- launch pad / entry')
    return '\n'.join(out)
