"""Chooses pins and paths of a wide bus together: chip to FPGA on two layers, when any free FPGA pin can carry any signal.

An exact integer model (scipy's HiGHS) on a grid of half the ball pitch: steps in the eight 45-degree directions, turns of 45 degrees only, one path
per point, no crossing diagonals, no diagonal beside a ball or a via, no single straight step between two diagonals (a jog). At 0.8 mm pitch the grid
is 0.4 mm: with 0.40 mm balls, 0.10 mm tracks and 0.45 mm vias every answer keeps 0.1 mm clearance, and vias on points of one parity keep
0.116 mm from each other. Check those numbers for other pitches. The caller turns the paths into tracks; run the board's DRC on them.
"""

DIRS = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]


def route(size, src, dst, shut, even=0, via=6, blocked=None, limit=60):
    """size: (columns, rows). src: {(layer, i, j): name}; dst: {(layer, i, j): name}, any source may end on any of them; shut: closed points.
    even: parity of i + j where a via may stand; via: its cost in grid steps; blocked(l, i, j, direction 0-7, or 8 for a via) -> True where other
    copper is too near. Returns {source name: (end name, path)}, or {} when there is no answer in the time limit (seconds)."""
    import numpy as np
    from scipy.optimize import Bounds, LinearConstraint, milp
    from scipy.sparse import csr_matrix
    nx, ny = size; blocked = blocked or (lambda *a: False)
    solid = set(shut) | set(src) | set(dst)       # copper of balls and supply vias: no diagonal passes beside it
    free = {(l, i, j) for l in (0, 1) for i in range(nx) for j in range(ny)} - set(shut) | set(src) | set(dst)
    var, cost = {}, []                            # (point, direction 0-7) a step; (point, 8) a via to the other layer; (point, 'S'/'T') start, end

    def new(k, c): var[k] = len(cost); cost.append(c)
    step = lambda p, d: (p[0], p[1] + DIRS[d][0], p[2] + DIRS[d][1])
    for p in sorted(free):
        l, i, j = p
        if p in src: new((p, 'S'), 0)
        if p in dst: new((p, 'T'), 0); continue
        for d, (di, dj) in enumerate(DIRS):
            q = step(p, d)
            if q not in free or q in src: continue
            if blocked(l, i, j, d): continue
            if di and dj and ((l, i + di, j) in solid or (l, i, j + dj) in solid): continue
            new((p, d), 1.414 if di and dj else 1.0)
        o = (1 - l, i, j)
        if (i + j) % 2 == even and o in free and o not in src and o not in dst and not blocked(l, i, j, 8): new((p, 8), via)
    rows, cols, vals, lo, hi = [], [], [], [], []

    def rule(terms, a, b):
        for k, c in terms: rows.append(len(lo)); cols.append(k); vals.append(c)
        lo.append(a); hi.append(b)
    g = var.get; into = {}
    for p in free:
        for d in range(8):
            k = g((step(p, (d + 4) % 8), d))
            if k is not None: into[p, d] = k
        k = g(((1 - p[0], *p[1:]), 8))
        if k is not None: into[p, 8] = k
    for p in sorted(free):
        ins = {d: into[p, d] for d in range(9) if (p, d) in into}; outs = {d: var[p, d] for d in range(9) if (p, d) in var}; s, t = g((p, 'S')), g((p, 'T'))
        if s is not None: rule([(s, 1)], 1, 1)
        rule([(k, 1) for k in ins.values()] + [(k, -1) for k in outs.values()] + ([(s, 1)] if s is not None else []) + ([(t, -1)] if t is not None else []), 0, 0)
        rule([(k, 1) for k in ins.values()] + ([(s, 1)] if s is not None else []), 0, 1)
        if t is None and s is None:
                            # a step is followed by one that turns 45 degrees at most, or by a via
            for d, k in ins.items():
                if d < 8: rule([(k, 1)] + [(outs[e], -1) for e in (d, (d + 1) % 8, (d - 1) % 8, 8) if e in outs], -9, 0)
            for d, k in outs.items():
                if d < 8: rule([(k, 1)] + [(ins[e], -1) for e in (d, (d + 1) % 8, (d - 1) % 8, 8) if e in ins], -9, 0)
        for d in (0, 2, 4, 6):                                        # no single straight step (0.4 mm) between two diagonals
            if d in outs:
                q = step(p, d); a = [into[p, e] for e in (1, 3, 5, 7) if (p, e) in into]; b = [var[q, e] for e in (1, 3, 5, 7) if (q, e) in var]
                if a and b: rule([(k, 1) for k in a + b] + [(outs[d], 1)], 0, 2)
    for l, i, j in sorted(free):                                      # one diagonal in a square; none beside a via
        square = [(l, i, j), (l, i + 1, j + 1), (l, i + 1, j), (l, i, j + 1)]
        up = [g((square[0], 1)), g((square[1], 5))]; down = [g((square[2], 3)), g((square[3], 7))]; up = [k for k in up if k is not None]; down = [k for k in down if k is not None]
        if up and down: rule([(k, 1) for k in up + down], 0, 1)
        for diag, others in ((up, square[2:]), (down, square[:2])):
            for q in others:
                v = [k for k in (g((q, 8)), into.get((q, 8))) if k is not None]
                if diag and v: rule([(k, 1) for k in diag + v], 0, 1)
    A = csr_matrix((vals, (rows, cols)), shape=(len(lo), len(cost)))
    r = milp(np.array(cost), constraints=LinearConstraint(A, lo, hi), integrality=np.ones(len(cost)), bounds=Bounds(0, 1), options={'time_limit': limit, 'mip_rel_gap': 0.02})
    if r.x is None: return {}
    out = {}
    for p, n in src.items():
        path = [p]
        while path[-1] not in dst:
            u = path[-1]; d = next(d for d in range(9) if g((u, d)) is not None and r.x[var[u, d]] > .5); path.append((1 - u[0], *u[1:]) if d == 8 else step(u, d))
        out[n] = (dst[path[-1]], path)
    return out
