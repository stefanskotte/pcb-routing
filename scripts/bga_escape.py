#!/usr/bin/env python3
"""How many routing layers does a BGA need? Counts, per layer, how many signal balls can leave the array.

    python3 bga_escape.py map.txt --pitch 0.8 --pad 0.4 --via 0.45 --track 0.1 --clearance 0.1
    python3 bga_escape.py --board board.kicad_pcb --ref U1 --pitch 0.8 --pad 0.4 [--power GND,+3V3,...]

map.txt: one line per ball row, one character per column: s = signal that must leave, p = power, ground or another
ball that only needs a via to a plane, n = not connected (pad, no via), . = no ball. Spaces are ignored.

The model (plain Python, reads only). Each layer is a max-flow problem: tracks run through the cells between the
obstacles, and each gap between two neighbours holds as many tracks as pad or via size, track and clearance allow.
  * Top layer: obstacles are the balls. Outer balls leave here WITHOUT a via; every other ball gets a dog-bone via in
    the cell on its outward side (which closes that cell on the top), or one in its pad with --via-in-pad.
  * Lower layers: obstacles are the vias only. A ball that left on the top has no via, so its place is free there.
    That is why "a via under every ball" costs layers (--via-every-ball shows by how much).
It is a lower bound for the array alone. It does not see what stands round the chip, whether the nets leave on the
side they are needed, length rules or plane cuts: leave a margin, and order the pins by destination.
"""
import argparse
import math
import sys
from collections import deque


class Flow:
    def __init__(self):
        self.to, self.cap, self.adj = [], [], {}

    def edge(self, a, b, c, back=0):
        for u, v, k in ((a, b, c), (b, a, back)):
            self.adj.setdefault(u, []).append(len(self.to))
            self.to.append(v)
            self.cap.append(k)

    def run(self, s, t):
        n = 0
        while True:
            prev, q = {s: None}, deque([s])
            while q and t not in prev:
                u = q.popleft()
                for e in self.adj.get(u, ()):
                    if self.cap[e] and self.to[e] not in prev:
                        prev[self.to[e]] = e
                        q.append(self.to[e])
            if t not in prev:
                return n
            v = t
            while prev[v] is not None:
                e = prev[v]
                self.cap[e] -= 1
                self.cap[e ^ 1] += 1
                v = self.to[e ^ 1]
            n += 1


def tracks(dist, r_a, r_b, w, c):
    """Tracks that fit between two obstacles (radius None: nothing there, half a clearance is kept for the next gap)."""
    free = dist - sum(c / 2 if r is None else r + c for r in (r_a, r_b))
    return max(0, int(math.floor((free + c) / (w + c) + 1e-9)))


def ring(r, c, rows, cols):
    return min(r, c, rows - 1 - r, cols - 1 - c)


def outward_cell(r, c, rows, cols):
    """Cell (between balls) diagonally outside ball r,c. Cell i,j lies between rows i-1,i and columns j-1,j."""
    return (r if r < rows / 2 else r + 1, c if c < cols / 2 else c + 1)


def escape(sources, radius, blocked, rows, cols, pitch, w, c):
    """Which of ``sources`` can leave on one layer. radius: {ball: obstacle radius}; blocked: closed cells."""
    f = Flow()
    S, T = 'S', 'T'
    rad = lambda r, k: radius.get((r, k))
    for i in range(rows + 1):
        for j in range(cols + 1):
            if (i, j) in blocked:
                continue
            q = [(i - 1, j - 1), (i, j), (i - 1, j), (i, j - 1)]
            diag = pitch * math.sqrt(2)
            f.edge(('i', i, j), ('o', i, j), min(tracks(diag, rad(*q[0]), rad(*q[1]), w, c),
                                                 tracks(diag, rad(*q[2]), rad(*q[3]), w, c)))
            if i in (0, rows) or j in (0, cols):
                f.edge(('o', i, j), T, 99)
            for a, b, p, r in ((i, j + 1, (i - 1, j), (i, j)), (i + 1, j, (i, j - 1), (i, j))):
                if a <= rows and b <= cols and (a, b) not in blocked:
                    k = tracks(pitch, rad(*p), rad(*r), w, c)
                    f.edge(('o', i, j), ('i', a, b), k)
                    f.edge(('o', a, b), ('i', i, j), k)
    first = {}
    for r, k in sources:
        first[r, k] = len(f.to)
        f.edge(S, ('b', r, k), 1)
        for i, j in ((r, k), (r + 1, k), (r, k + 1), (r + 1, k + 1)):
            if (i, j) not in blocked:
                f.edge(('b', r, k), ('i', i, j), 1)
    f.run(S, T)
    return {b for b, e in first.items() if not f.cap[e]}


def plan(grid, pitch, pad, via, w, c, via_in_pad=False, via_every_ball=False, max_layers=8):
    """List of sets: the balls that leave on the top layer, then on each further routing layer."""
    rows, cols = len(grid), max(map(len, grid))
    kind = {(r, k): ch for r, row in enumerate(grid) for k, ch in enumerate(row) if ch in 'spn'}
    sig = {b for b, ch in kind.items() if ch == 's'}
    pads = {b: pad / 2 for b in kind}
    best = set()
    for depth in range(1, (min(rows, cols) + 1) // 2 + 1):
        out = set() if via_every_ball else {b for b in sig if ring(*b, rows, cols) < depth}
        while out:                          # a ball that stays gets a via, which may close a cell for the others
            blocked = set() if via_in_pad else {outward_cell(*b, rows, cols) for b, ch in kind.items()
                                                if ch != 'n' and b not in out}
            got = escape(out, pads, blocked, rows, cols, pitch, w, c)
            if got == out:
                break
            out = got
        if len(out) > len(best):
            best = out
    layers, left = [best], sig - best
    vias = {b: via / 2 for b, ch in kind.items() if ch != 'n' and b not in best}
    while left and len(layers) < max_layers:
        got = escape(left, vias, set(), rows, cols, pitch, w, c)
        if not got:
            break
        layers.append(got)
        left -= got
    return layers, left


def read_board(path, ref, power):
    from kicad_board import load       # same folder
    part = next((p for p in load(path)['parts'] if p['ref'] == ref), None)
    if not part:
        sys.exit(f'{ref} not found')
    pads = [(round(p['at'][0], 2), round(p['at'][1], 2), p['net']) for p in part['pads']]
    xs, ys = sorted({p[0] for p in pads}), sorted({p[1] for p in pads})
    g = [['.'] * len(xs) for _ in ys]
    for x, y, n in pads:
        g[ys.index(y)][xs.index(x)] = 'n' if not n or n.startswith('unconnected-') else 'p' if n in power else 's'
    return [''.join(r) for r in g]


def main(argv=None):
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument('map', nargs='?')
    a.add_argument('--board'), a.add_argument('--ref', default='U1'), a.add_argument('--power', default='GND')
    for n, d in (('pitch', 0.8), ('pad', 0.4), ('via', 0.45), ('track', 0.1), ('clearance', 0.1)):
        a.add_argument('--' + n, type=float, default=d)
    a.add_argument('--via-in-pad', action='store_true'), a.add_argument('--via-every-ball', action='store_true')
    a.add_argument('--show', action='store_true', help='draw the map with the layer number of each signal ball')
    o = a.parse_args(argv)
    if o.board:
        grid = read_board(o.board, o.ref, set(o.power.split(',')))
    elif o.map:
        grid = [l.replace(' ', '').strip() for l in open(o.map) if l.strip() and not l.startswith('#')]
    else:
        a.error('give a map or --board')
    layers, left = plan(grid, o.pitch, o.pad, o.via, o.track, o.clearance, o.via_in_pad, o.via_every_ball)
    rows, cols = len(grid), max(map(len, grid))
    print(f'{sum(r.count("s") for r in grid)} signals, {sum(r.count("p") for r in grid)} power')
    for i, l in enumerate(layers):
        rings = [sum(ring(*b, rows, cols) == k for b in l) for k in range((min(rows, cols) + 1) // 2)]
        while rings and not rings[-1]:
            rings.pop()
        print(f'routing layer {i + 1}{" (top, no vias)" if not i else ""}: {len(l)} leave, by ring from outside {rings}')
    print(f'left inside: {len(left)}')
    if o.show:
        n = {b: str(i + 1) for i, l in enumerate(layers) for b in l}
        for r, row in enumerate(grid):
            print(' '.join(n.get((r, k), '!' if ch == 's' else {'p': '+', 'n': '-'}.get(ch, ' ')) for k, ch in enumerate(row)))
    return 1 if left else 0


if __name__ == '__main__':
    sys.exit(main())
