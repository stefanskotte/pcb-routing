# Reference copy from ~/Devel/ralice/tools/boards/dropin_scripted.py at 6367eb6 (copied 2026-12-13). Project-bound: adapt it, it does not run from here.
"""Deterministic scripted routes for the drop-in board (plan dropin-board rev 1, Task 9, controller ruling).

Freerouting leaves a few FPGA-ball connections open after the bga stage. The generator closes them with this
45-degree grid maze router instead of by hand: same board in, same copper out, every run. It runs on the board with
every earlier stage imported and locked, connects the two copper items KiCad's DRC reports as unconnected for each
listed net, and adds the route as locked tracks and vias (like the fan-out stubs). The board's DRC checks the result.

Router: A* on a GRID mm grid over the routing layers (no plane layers), eight directions (0/45/90 degrees only),
a cost per bend (so no stacked small kinks) and per via. A cell is open for a track when its centre keeps the
netclass clearance plus half the track width (plus MARGIN) from every other net's copper, the keepouts and the
board edge; a via cell also keeps the via ring clear on every routing layer and its drill HOLE_TO_HOLE from every
other drill. Runs under KiCad's Python (pcbnew).
"""
from __future__ import annotations

import heapq
import math
from typing import Dict, List, Optional, Sequence, Tuple

import pcbnew

GRID = 0.05
TRACK = 0.127
CLEARANCE = 0.1
MARGIN = 0.005                # grid rounding; the board DRC checks the routes
VIA_D, VIA_DRILL = 0.45, 0.2
HOLE_TO_HOLE = 0.5            # drill edge to drill edge (board rule)
EDGE_CLEARANCE = 0.3
BEND = 1.0                    # mm-equivalent cost of a 45-degree bend (two make a jog cost more than a detour)
VIA_COST = 1.5
WINDOW = 8.0                  # search window margin round the two ends (mm)
ROUTE_LAYERS = ("F.Cu", "In2.Cu", "In3.Cu", "In5.Cu", "B.Cu")
DIRS = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]


def _mm(v) -> float:
    return v / 1e6


def _seg_dist(px, py, ax, ay, bx, by) -> float:
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


class Grid:
    """Track and via masks of one search window."""

    def __init__(self, b, net: str, x0: float, y0: float, x1: float, y1: float, rippable=None, keep=None):
        self.b, self.net = b, net
        self.rippable = rippable or {}       # net -> rip cost: their copper is passable, at that cost per cell
        self.keep = keep or set()            # KIIDs of rippable-net items that stay obstacles (dog-bones)
        self.own_t = {L: {} for L in ROUTE_LAYERS}   # cell -> set of rippable nets in the way, per layer
        self.own_v = {}
        x0, y0 = math.floor(x0 / GRID) * GRID, math.floor(y0 / GRID) * GRID     # grid on whole GRID steps
        self.x0, self.y0 = x0, y0
        self.netvia = set()          # cells of the net's own vias: a free layer change
        self.nx, self.ny = int((x1 - x0) / GRID) + 1, int((y1 - y0) / GRID) + 1
        self.layer_ids = {n: b.GetLayerID(n) for n in ROUTE_LAYERS}
        n = self.nx * self.ny
        self.track = {L: bytearray(n) for L in ROUTE_LAYERS}     # 1 = blocked
        self.via = bytearray(n)
        self._build()

    def xy(self, i: int, j: int) -> Tuple[float, float]:
        return self.x0 + i * GRID, self.y0 + j * GRID

    def ij(self, x: float, y: float) -> Tuple[int, int]:
        return int(round((x - self.x0) / GRID)), int(round((y - self.y0) / GRID))

    def _cells(self, xa, ya, xb, yb):
        i0, j0 = max(0, int((xa - self.x0) / GRID)), max(0, int((ya - self.y0) / GRID))
        i1, j1 = min(self.nx - 1, int((xb - self.x0) / GRID) + 1), min(self.ny - 1, int((yb - self.y0) / GRID) + 1)
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                yield i, j

    def _mark_seg(self, masks, ax, ay, bx, by, r):
        for i, j in self._cells(min(ax, bx) - r, min(ay, by) - r, max(ax, bx) + r, max(ay, by) + r):
            x, y = self.xy(i, j)
            if _seg_dist(x, y, ax, ay, bx, by) < r:
                k = j * self.nx + i
                for m in masks:
                    m[k] = 1

    def _mark_shape(self, masks, shape, bbox, r):
        """Cells within r of a pcbnew SHAPE (pads, zones)."""
        rn = int(r * 1e6)
        for i, j in self._cells(_mm(bbox.GetLeft()) - r, _mm(bbox.GetTop()) - r, _mm(bbox.GetRight()) + r,
                                _mm(bbox.GetBottom()) + r):
            x, y = self.xy(i, j)
            if shape.Collide(pcbnew.VECTOR2I(int(round(x * 1e6)), int(round(y * 1e6))), rn):
                k = j * self.nx + i
                for m in masks:
                    m[k] = 1

    def _own_seg(self, owners, ax, ay, bx, by, r, net):
        for i, j in self._cells(min(ax, bx) - r, min(ay, by) - r, max(ax, bx) + r, max(ay, by) + r):
            x, y = self.xy(i, j)
            if _seg_dist(x, y, ax, ay, bx, by) < r:
                k = j * self.nx + i
                for o in owners:
                    o.setdefault(k, set()).add(net)

    def _build(self):
        b = self.b
        rt = CLEARANCE + TRACK / 2 + MARGIN          # track centre to other copper
        rv = CLEARANCE + VIA_D / 2 + MARGIN          # via centre to other copper
        drills = []
        for t in b.GetTracks():
            if t.GetClass() == "PCB_VIA":
                p = t.GetPosition()
                x, y, rad = _mm(p.x), _mm(p.y), _mm(t.GetWidth()) / 2
                if t.GetNetname() == self.net:
                    self.netvia.add(self.ij(x, y))
                    continue
                drills.append((x, y, _mm(t.GetDrillValue()) / 2))
                if t.GetNetname() in self.rippable and t.m_Uuid.AsString() not in self.keep:
                    drills.pop()
                    self._own_seg(list(self.own_t.values()), x, y, x, y, rad + rt, t.GetNetname())
                    self._own_seg([self.own_v], x, y, x, y, rad + rv, t.GetNetname())
                    continue
                self._mark_seg(list(self.track.values()), x, y, x, y, rad + rt)
                self._mark_seg([self.via], x, y, x, y, rad + rv)
                continue
            if t.GetNetname() == self.net:
                continue
            ln = t.GetLayerName()
            if ln not in self.track:
                continue
            s, e = t.GetStart(), t.GetEnd()
            hw = _mm(t.GetWidth()) / 2
            if t.GetNetname() in self.rippable and t.m_Uuid.AsString() not in self.keep:
                self._own_seg([self.own_t[ln]], _mm(s.x), _mm(s.y), _mm(e.x), _mm(e.y), hw + rt, t.GetNetname())
                self._own_seg([self.own_v], _mm(s.x), _mm(s.y), _mm(e.x), _mm(e.y), hw + rv, t.GetNetname())
                continue
            self._mark_seg([self.track[ln]], _mm(s.x), _mm(s.y), _mm(e.x), _mm(e.y), hw + rt)
            self._mark_seg([self.via], _mm(s.x), _mm(s.y), _mm(e.x), _mm(e.y), hw + rv)
        for fp in b.GetFootprints():
            for pad in fp.Pads():
                if pad.HasHole():
                    p = pad.GetPosition()
                    drills.append((_mm(p.x), _mm(p.y), _mm(max(pad.GetDrillSize().x, pad.GetDrillSize().y)) / 2))
                if pad.GetNetname() == self.net and pad.GetNetname():
                    continue
                for ln, m in self.track.items():
                    lid = self.layer_ids[ln]
                    if not pad.IsOnLayer(lid):
                        continue
                    shape = pad.GetEffectiveShape(lid)
                    self._mark_shape([m], shape, pad.GetBoundingBox(), rt)
                    self._mark_shape([self.via], shape, pad.GetBoundingBox(), rv)
        for z in b.Zones():
            for ln, m in self.track.items():
                lid = self.layer_ids[ln]
                if not z.IsOnLayer(lid):
                    continue
                if z.GetIsRuleArea():
                    if not (z.GetDoNotAllowTracks() or z.GetDoNotAllowVias()):
                        continue
                    r_t, r_v = TRACK / 2 + MARGIN, VIA_D / 2 + MARGIN
                elif z.GetNetname() == self.net:
                    continue
                else:
                    r_t, r_v = rt, rv
                poly = z.Outline()
                shape = pcbnew.SHAPE_POLY_SET(poly)
                if not z.GetIsRuleArea() or z.GetDoNotAllowTracks():
                    self._mark_shape([m], shape, z.GetBoundingBox(), r_t)
                if not z.GetIsRuleArea() or z.GetDoNotAllowVias():
                    self._mark_shape([self.via], shape, z.GetBoundingBox(), r_v)
        # drills: hole to hole
        for x, y, r in drills:
            self._mark_seg([self.via], x, y, x, y, r + VIA_DRILL / 2 + HOLE_TO_HOLE + MARGIN)
        # board edge
        bb = b.GetBoardEdgesBoundingBox()
        ex0, ey0, ex1, ey1 = _mm(bb.GetLeft()), _mm(bb.GetTop()), _mm(bb.GetRight()), _mm(bb.GetBottom())
        for j in range(self.ny):
            for i in range(self.nx):
                x, y = self.xy(i, j)
                d = min(x - ex0, ex1 - x, y - ey0, ey1 - y)
                k = j * self.nx + i
                if d < EDGE_CLEARANCE + TRACK / 2 + MARGIN:
                    for m in self.track.values():
                        m[k] = 1
                if d < EDGE_CLEARANCE + VIA_D / 2 + MARGIN:
                    self.via[k] = 1


def _ends(b, net: str, item) -> List[Tuple[str, float, float]]:
    """(layer, x, y) start points of a DRC unconnected item description."""
    x, y = item["pos"]["x"], item["pos"]["y"]
    d = item["description"]
    if d.startswith("Via") or " - " in d.split(" on ")[-1]:
        return [(L, x, y) for L in ROUTE_LAYERS]
    layer = d.split(" on ")[-1].split(",")[0].strip()
    if layer not in ROUTE_LAYERS:
        return [(L, x, y) for L in ROUTE_LAYERS]
    return [(layer, x, y)]


def route_pair(b, net: str, a_items, b_items, escape: Optional[Tuple[float, float, float]] = None, rippable=None,
               keep=None):
    """A* from any of a_items to any of b_items (or, with ``escape`` = (cx, cy, r), to any free cell at Chebyshev
    distance >= r from (cx, cy)): ([(layer, i, j)] cells, Grid), or None."""
    if escape is not None:
        cx, cy, r = escape
        b_items = [(L, cx + dx * (r + 0.5), cy + dy * (r + 0.5)) for L in ROUTE_LAYERS for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))]
    pts = [(x, y) for _, x, y in a_items + b_items]
    x0 = min(p[0] for p in pts) - WINDOW
    y0 = min(p[1] for p in pts) - WINDOW
    x1 = max(p[0] for p in pts) + WINDOW
    y1 = max(p[1] for p in pts) + WINDOW
    g = Grid(b, net, x0, y0, x1, y1, rippable, keep)
    Ls = list(ROUTE_LAYERS)
    if escape is None:
        goal = {(Ls.index(L),) + g.ij(x, y) for L, x, y in b_items}
        gx = sum(x for _, x, _ in b_items) / len(b_items)
        gy = sum(y for _, _, y in b_items) / len(b_items)

        def h(i, j):
            x, y = g.xy(i, j)
            dx, dy = abs(x - gx), abs(y - gy)
            return max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)

        def is_goal(li, i, j):
            return (li, i, j) in goal
    else:
        goal = set()

        def h(i, j):
            x, y = g.xy(i, j)
            return max(0.0, r - max(abs(x - cx), abs(y - cy)))

        def is_goal(li, i, j):
            x, y = g.xy(i, j)
            return max(abs(x - cx), abs(y - cy)) >= r

    heap, best, prev = [], {}, {}
    seq = 0
    for L, x, y in a_items:
        i, j = g.ij(x, y)
        s = (Ls.index(L), i, j, 8)
        best[s] = 0.0
        heapq.heappush(heap, (h(i, j), seq, 0.0, s))
        seq += 1
    found = None
    while heap:
        f, _, c, s = heapq.heappop(heap)
        if c > best.get(s, math.inf):
            continue
        li, i, j, d = s
        if is_goal(li, i, j):
            found = s
            break
        k = j * g.nx + i
        # moves on the layer
        for nd, (di, dj) in enumerate(DIRS):
            if d != 8:
                turn = min((nd - d) % 8, (d - nd) % 8)
                if turn > 2:
                    continue
                tc = BEND * turn
            else:
                tc = 0.0
            ni, nj = i + di, j + dj
            if not (0 <= ni < g.nx and 0 <= nj < g.ny):
                continue
            nk = nj * g.nx + ni
            if g.track[Ls[li]][nk] and (li, ni, nj) not in goal:
                continue
            own = g.own_t[Ls[li]].get(nk)
            rc = sum(g.rippable[o] for o in own) if own else 0.0
            if di and dj:       # a diagonal step must not cut a blocked corner
                if g.track[Ls[li]][j * g.nx + ni] and g.track[Ls[li]][nj * g.nx + i]:
                    continue
            ns = (li, ni, nj, nd)
            nc = c + GRID * (math.sqrt(2) if di and dj else 1.0) + tc + rc
            if nc < best.get(ns, math.inf):
                best[ns] = nc
                prev[ns] = s
                seq += 1
                heapq.heappush(heap, (nc + h(ni, nj), seq, nc, ns))
        # via: free at the net's own vias
        if (i, j) in g.netvia:
            for lj in range(len(Ls)):
                if lj == li:
                    continue
                ns = (lj, i, j, 8)
                nc = c + 0.05
                if nc < best.get(ns, math.inf):
                    best[ns] = nc
                    prev[ns] = s
                    seq += 1
                    heapq.heappush(heap, (nc + h(i, j), seq, nc, ns))
        elif not g.via[k]:
            for lj in range(len(Ls)):
                if lj == li or g.track[Ls[lj]][k]:
                    continue
                own = g.own_v.get(k)
                ns = (lj, i, j, 8)
                nc = c + VIA_COST + (sum(g.rippable[o] for o in own) if own else 0.0)
                if nc < best.get(ns, math.inf):
                    best[ns] = nc
                    prev[ns] = s
                    seq += 1
                    heapq.heappush(heap, (nc + h(i, j), seq, nc, ns))
    if found is None:
        return None
    path = [found]
    while path[-1] in prev:
        path.append(prev[path[-1]])
    path.reverse()
    return [(Ls[s[0]], s[1], s[2]) for s in path], g


def _segments(cells, g):
    """Cells -> [(layer, (x, y), (x, y))] merged straight runs and [(x, y)] via positions."""
    segs, vias = [], []
    run = [cells[0]]
    for c in cells[1:]:
        p = run[-1]
        if c[0] != p[0]:
            if (c[1], c[2]) not in g.netvia:
                vias.append(g.xy(c[1], c[2]))
            if len(run) > 1:
                segs.append((p[0], run[0], p))
            run = [c]
            continue
        if len(run) >= 2:
            q = run[-2]
            if (c[1] - p[1], c[2] - p[2]) != (p[1] - q[1], p[2] - q[2]):
                segs.append((p[0], run[0], p))
                run = [p]
        run.append(c)
    if len(run) > 1:
        segs.append((run[-1][0], run[0], run[-1]))
    return [(L, g.xy(a[1], a[2]), g.xy(z[1], z[2])) for L, a, z in segs], vias


def add_route(b, net: str, segs, vias) -> None:
    n = b.GetNetsByName()[net]
    for L, a, z in segs:
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(pcbnew.VECTOR2I(int(round(a[0] * 1e6)), int(round(a[1] * 1e6))))
        t.SetEnd(pcbnew.VECTOR2I(int(round(z[0] * 1e6)), int(round(z[1] * 1e6))))
        t.SetWidth(int(TRACK * 1e6))
        t.SetLayer(b.GetLayerID(L))
        t.SetNet(n)
        t.SetLocked(True)
        b.Add(t)
    for x, y in vias:
        v = pcbnew.PCB_VIA(b)
        v.SetPosition(pcbnew.VECTOR2I(int(round(x * 1e6)), int(round(y * 1e6))))
        v.SetWidth(int(VIA_D * 1e6))
        v.SetDrill(int(VIA_DRILL * 1e6))
        v.SetNet(n)
        v.SetLocked(True)
        b.Add(v)


def _pad_items(b, pad) -> List[Tuple[str, float, float]]:
    p = pad.GetPosition()
    return [(L, _mm(p.x), _mm(p.y)) for L in ROUTE_LAYERS if pad.IsOnLayer(b.GetLayerID(L))]


def route_net(b, net: str) -> dict:
    """Connect every pad of ``net`` from its FPGA ball outward: the ball's pad first, then the nearest unconnected
    pad from everything routed so far. Adds the copper to ``b``; returns {"segments", "vias"} or {"failed": pad}."""
    pads = [p for fp in b.GetFootprints() for p in fp.Pads() if p.GetNetname() == net]
    pads.sort(key=lambda p: (p.GetParentFootprint().GetReference() != "U1", p.GetParentFootprint().GetReference(),
                             p.GetNumber()))
    done = _pad_items(b, pads[0])
    rec = {"segments": [], "vias": []}
    rest = pads[1:]
    while rest:
        x0, y0 = done[0][1], done[0][2]
        rest.sort(key=lambda p: (math.hypot(_mm(p.GetPosition().x) - x0, _mm(p.GetPosition().y) - y0),
                                 p.GetParentFootprint().GetReference(), p.GetNumber()))
        pad = rest.pop(0)
        res = route_pair(b, net, done, _pad_items(b, pad))
        if res is None:
            return {"failed": "%s:%s" % (pad.GetParentFootprint().GetReference(), pad.GetNumber())}
        cells, g = res
        segs, vias = _segments(cells, g)
        add_route(b, net, segs, vias)
        rec["segments"] += segs
        rec["vias"] += vias
        done = done + [(L, *g.xy(i, j)) for L, i, j in cells]
    return rec


ESCAPE_R = 7.5      # escapes end outside this Chebyshev radius round the BGA centre (its balls reach 6.0 mm)


def route_escape(b, net: str, centre: Tuple[float, float]) -> dict:
    """Escape route of ``net`` from its FPGA ball to just outside the BGA (ESCAPE_R); Freerouting connects the rest."""
    pad = next(p for p in b.FindFootprintByReference("U1").Pads() if p.GetNetname() == net)
    res = route_pair(b, net, _pad_items(b, pad), [], escape=(centre[0], centre[1], ESCAPE_R))
    if res is None:
        return {"failed": "U1:%s" % pad.GetNumber()}
    cells, g = res
    segs, vias = _segments(cells, g)
    add_route(b, net, segs, vias)
    return {"segments": segs, "vias": vias}


def route_escapes(pcb_path: str, nets: Sequence[str], centre: Tuple[float, float]) -> Dict[str, dict]:
    b = pcbnew.LoadBoard(pcb_path)
    out = {n: route_escape(b, n, centre) for n in nets}
    pcbnew.SaveBoard(pcb_path, b)
    return out


def route_nets(pcb_path: str, nets: Sequence[str]) -> Dict[str, dict]:
    """route_net for each of ``nets`` in order on the board file; saves it. Deterministic."""
    b = pcbnew.LoadBoard(pcb_path)
    out = {n: route_net(b, n) for n in nets}
    pcbnew.SaveBoard(pcb_path, b)
    return out


def route_open(pcb_path: str, report: dict, nets: Sequence[str]) -> Dict[str, dict]:
    """Route every unconnected pair of ``nets`` in the DRC ``report`` of ``pcb_path`` (in report order, which is
    deterministic for a given board); save the board. Returns {net: {"segments", "vias"} or {"failed": True}}."""
    b = pcbnew.LoadBoard(pcb_path)
    out: Dict[str, dict] = {}
    for u in report["unconnected_items"]:
        de = u["items"][0]["description"]
        net = de[de.find("[") + 1:de.find("]")]
        if net not in nets:
            continue
        a_items = _ends(b, net, u["items"][0])
        b_items = _ends(b, net, u["items"][1])
        res = route_pair(b, net, a_items, b_items)
        if res is None:
            out.setdefault(net, {"failed": True})
            continue
        cells, g = res
        segs, vias = _segments(cells, g)
        add_route(b, net, segs, vias)
        rec = out.setdefault(net, {"segments": [], "vias": []})
        rec.setdefault("segments", []).extend(segs)
        rec.setdefault("vias", []).extend(vias)
    pcbnew.SaveBoard(pcb_path, b)
    return out


# --- rip-up for the residual opens ------------------------------------------------------------------------------------
RIP_COST = 4.0          # per grid cell through another stage-4 net's copper: rip only where no detour is
RIP_COST_SETTLED = 40.0 # through a net this pass has already rerouted
MAX_ROUTES = 120


def _crossed(cells, g) -> set:
    out = set()
    prev = None
    for L, i, j in cells:
        k = j * g.nx + i
        out |= g.own_t[L].get(k, set())
        if prev is not None and prev[0] != L and (i, j) not in g.netvia:
            out |= g.own_v.get(k, set())
        prev = (L, i, j)
    return out


def _ball_keep(b, nets) -> set:
    """KIIDs of the dog-bone stub and via of each net's FPGA ball: never ripped."""
    keep = set()
    balls = {p.GetNetname(): p for p in b.FindFootprintByReference("U1").Pads() if p.GetNetname() in nets}
    for t in b.GetTracks():
        pad = balls.get(t.GetNetname())
        if pad is None:
            continue
        bx, by = _mm(pad.GetPosition().x), _mm(pad.GetPosition().y)
        pts = [t.GetPosition()] if t.GetClass() == "PCB_VIA" else [t.GetStart(), t.GetEnd()]
        if all(math.hypot(_mm(p.x) - bx, _mm(p.y) - by) < 0.7 for p in pts):
            keep.add(t.m_Uuid.AsString())
    return keep


def _rip(b, nets, keep: set, path: str):
    """Delete the copper of ``nets`` but their kept dog-bones (Delete, not Remove: pcbnew's track list cannot be
    walked again after a Remove from Python). Returns ``b``."""
    nets = set(nets)
    for t in [t for t in b.GetTracks() if t.GetNetname() in nets and t.m_Uuid.AsString() not in keep]:
        b.Delete(t)
    return b


def _route_whole(b, net: str, rippable: Dict[str, float], keep: set):
    """route_net with rip-up allowed; returns (record, crossed nets)."""
    pads = [p for fp in b.GetFootprints() for p in fp.Pads() if p.GetNetname() == net]
    pads.sort(key=lambda p: (p.GetParentFootprint().GetReference() != "U1", p.GetParentFootprint().GetReference(),
                             p.GetNumber()))
    done = _pad_items(b, pads[0])
    rest = pads[1:]
    plan = []
    crossed = set()
    while rest:
        x0, y0 = done[0][1], done[0][2]
        rest.sort(key=lambda p: (math.hypot(_mm(p.GetPosition().x) - x0, _mm(p.GetPosition().y) - y0),
                                 p.GetParentFootprint().GetReference(), p.GetNumber()))
        pad = rest.pop(0)
        res = route_pair(b, net, done, _pad_items(b, pad), rippable={k: v for k, v in rippable.items() if k != net},
                         keep=keep)
        if res is None:
            return None, set()
        cells, g = res
        crossed |= _crossed(cells, g)
        plan.append(_segments(cells, g))
        done = done + [(L, *g.xy(i, j)) for L, i, j in cells]
    return plan, crossed


def route_with_ripup(pcb_path: str, nets: Sequence[str], rippable: Sequence[str]) -> dict:
    """Connect ``nets`` (open after the bga stage) by ripping up the stage copper of the ``rippable`` nets in their
    way and rerouting those in turn (their FPGA-ball dog-bones stay). Deterministic: a FIFO of nets, each routed
    from scratch with rip costs that rise for nets this pass has already rerouted. Saves the board; returns
    {"routed": [nets in order], "failed": [...]}."""
    b = pcbnew.LoadBoard(pcb_path)
    rip_set = set(rippable) | set(nets)
    keep = _ball_keep(b, rip_set)
    settled: List[str] = []
    queue = list(nets)
    b = _rip(b, queue, keep, pcb_path)
    log = []
    count = 0
    while queue:
        net = queue.pop(0)
        count += 1
        if count > MAX_ROUTES:
            return {"routed": log, "failed": [net] + queue}
        costs = {n: (RIP_COST_SETTLED if n in settled else RIP_COST) for n in rip_set if n not in queue}
        plan, crossed = _route_whole(b, net, costs, keep)
        if plan is None:
            return {"routed": log, "failed": [net] + queue}
        for n in sorted(crossed):
            if n in settled:
                settled.remove(n)
            queue.append(n)
        if crossed:
            b = _rip(b, crossed, keep, pcb_path)
        for segs, vias in plan:
            add_route(b, net, segs, vias)
        settled.append(net)
        log.append(net)
    pcbnew.SaveBoard(pcb_path, b)
    return {"routed": log, "failed": []}
