# Reference copy from a500pico-usb/hardware-a1200kbd/route.py (copied 2026-12-16). Project-bound: adapt it, it does not run from here.
"""Routes a1200kbd_placed.kicad_pcb -> a1200kbd.kicad_pcb with a deterministic 45-degree grid A*.
Run with KiCad's Python (pcbnew).

Adapted from the pcb-routing skill's references/code/astar_router_ralice.py (owner's standard, SKILL.md section 1/4):
  - eight directions; the search allows only 45-degree turns, and a turn needs a straight run of at least
    JOG_MIN (0.502 mm) since the previous turn, so no 90-degree corner, jog, compact 90 or staircase can come out;
  - a cell is open when its centre keeps clearance + half the track width + MARGIN from other nets' copper;
    a via cell also keeps its ring clear on every routing layer and its drill clear of every other drill;
  - cost per bend and per via; window round the ends; added as locked tracks and vias.
Plane net: GND (In1.Cu) - a GND pad is done when it reaches a via (any via joins the plane) or GND copper.
Routing layers: F.Cu, In2.Cu, B.Cu (B.Cu holds the 31 fixed lines; the router may drop a via onto its own line).
No Freerouting (owner, 2026-12-10).
"""
from __future__ import annotations

import hashlib
import heapq
import json
import math
import subprocess
import sys
from pathlib import Path

import pcbnew

sys.path.insert(0, str(Path(__file__).resolve().parent))
from netlist import CLEARANCE, LINE_W, POWER_W, PROJECT, TRACK_W, VIA_D, VIA_DRILL  # noqa: E402

HERE = Path(__file__).resolve().parent
SRC = HERE / f"{PROJECT}_placed.kicad_pcb"
OUT = HERE / f"{PROJECT}.kicad_pcb"
KICAD_CLI = "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli"

GRID = 0.05
MARGIN = 0.005
HOLE_TO_HOLE = 0.25          # drill edge to drill edge
EDGE_CLEARANCE = 0.3
BEND = 1.0                   # mm-equivalent cost of a 45-degree bend
VIA_COST = 1.5
JOG_MIN = 0.502              # straight run needed between two turns (SKILL.md: jog / compact 90 limit 0.5 mm)
WINDOW = 6.0
ROUTE_LAYERS = ("F.Cu", "In2.Cu", "B.Cu")
LAYER_COST = {"F.Cu": 1.0, "In2.Cu": 1.0, "B.Cu": 1.6}      # keep B.Cu for the lines where possible
PLANE_NETS = {"GND"}
DIRS = [(1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1)]
STEP = [GRID * (math.sqrt(2) if dx and dy else 1.0) for dx, dy in DIRS]
RUNCAP = int(math.ceil(JOG_MIN / GRID)) + 1
HW = 1.3                     # heuristic weight (weighted A*: a little longer paths, far fewer expansions)
LAST = {}


def width_of(net: str) -> float:
    if net in ("+5V", "+3V3", "GND"):
        return POWER_W
    if net.startswith("L"):
        return TRACK_W       # the chip-side taps of a line are ordinary signal width
    return TRACK_W


def _mm(v) -> float:
    return v / 1e6


def _seg_dist(px, py, ax, ay, bx, by) -> float:
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


class Grid:
    """Track and via masks of one search window for one net."""

    def __init__(self, b, net: str, x0, y0, x1, y1):
        self.b, self.net = b, net
        self.w = width_of(net)
        x0, y0 = math.floor(x0 / GRID) * GRID, math.floor(y0 / GRID) * GRID
        self.x0, self.y0 = x0, y0
        self.nx, self.ny = int((x1 - x0) / GRID) + 1, int((y1 - y0) / GRID) + 1
        self.layer_ids = {n: b.GetLayerID(n) for n in ROUTE_LAYERS}
        n = self.nx * self.ny
        self.track = {L: bytearray(n) for L in ROUTE_LAYERS}
        self.via = bytearray(n)
        self.netvia = set()
        self._build()

    def xy(self, i, j):
        return round(self.x0 + i * GRID, 4), round(self.y0 + j * GRID, 4)

    def ij(self, x, y):
        return int(round((x - self.x0) / GRID)), int(round((y - self.y0) / GRID))

    def inside(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny

    def _cells(self, xa, ya, xb, yb):
        i0, j0 = max(0, int((xa - self.x0) / GRID)), max(0, int((ya - self.y0) / GRID))
        i1 = min(self.nx - 1, int((xb - self.x0) / GRID) + 1)
        j1 = min(self.ny - 1, int((yb - self.y0) / GRID) + 1)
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
        rn = int(r * 1e6)
        for i, j in self._cells(_mm(bbox.GetLeft()) - r, _mm(bbox.GetTop()) - r, _mm(bbox.GetRight()) + r,
                                _mm(bbox.GetBottom()) + r):
            x, y = self.xy(i, j)
            if shape.Collide(pcbnew.VECTOR2I(int(round(x * 1e6)), int(round(y * 1e6))), rn):
                k = j * self.nx + i
                for m in masks:
                    m[k] = 1

    def _build(self):
        b = self.b
        rt = CLEARANCE + self.w / 2 + MARGIN
        rv = CLEARANCE + VIA_D / 2 + MARGIN
        drills = []
        for t in b.GetTracks():
            if t.GetClass() == "PCB_VIA":
                p = t.GetPosition()
                x, y, rad = _mm(p.x), _mm(p.y), _mm(t.GetWidth()) / 2
                drills.append((x, y, _mm(t.GetDrillValue()) / 2))
                if t.GetNetname() == self.net:
                    self.netvia.add(self.ij(x, y))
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
            self._mark_seg([self.track[ln]], _mm(s.x), _mm(s.y), _mm(e.x), _mm(e.y), hw + rt)
            self._mark_seg([self.via], _mm(s.x), _mm(s.y), _mm(e.x), _mm(e.y), hw + rv)
        for fp in b.GetFootprints():
            for pad in fp.Pads():
                if pad.HasHole():
                    p = pad.GetPosition()
                    drills.append((_mm(p.x), _mm(p.y), _mm(max(pad.GetDrillSize().x, pad.GetDrillSize().y)) / 2))
                own = pad.GetNetname() == self.net and pad.GetNetname() != ""
                for ln, m in self.track.items():
                    lid = self.layer_ids[ln]
                    if not pad.IsOnLayer(lid):
                        continue
                    shape = pad.GetEffectiveShape(lid)
                    if not own:
                        self._mark_shape([m], shape, pad.GetBoundingBox(), rt)
                        self._mark_shape([self.via], shape, pad.GetBoundingBox(), rv)
                if own and pad.HasHole():
                    # no via crowding its own plated pad either: the copper between them necks down
                    shape = pad.GetEffectiveShape(self.layer_ids["F.Cu"])
                    self._mark_shape([self.via], shape, pad.GetBoundingBox(), VIA_D / 2 + CLEARANCE)
                if own and not pad.HasHole():
                    # no via inside an SMD pad of the own net (no via-in-pad)
                    shape = pad.GetEffectiveShape(self.layer_ids["F.Cu"])
                    self._mark_shape([self.via], shape, pad.GetBoundingBox(), VIA_D / 2 + 0.05)
        for x, y, r in drills:
            self._mark_seg([self.via], x, y, x, y, r + VIA_DRILL / 2 + HOLE_TO_HOLE + MARGIN)
        # no F.Cu track under J3's housing (it lies on the board; tracks there also squeeze between its pads)
        from netlist import Y3
        j3_top = Y3 - 1.25 - 0.8 - CLEARANCE
        for j in range(self.ny):
            if self.y0 + j * GRID > j3_top:
                row = j * self.nx
                for i in range(self.nx):
                    self.track["F.Cu"][row + i] = 1
        bb = b.GetBoardEdgesBoundingBox()
        ex0, ey0, ex1, ey1 = _mm(bb.GetLeft()), _mm(bb.GetTop()), _mm(bb.GetRight()), _mm(bb.GetBottom())
        for j in range(self.ny):
            y = self.y0 + j * GRID
            for i in range(self.nx):
                x = self.x0 + i * GRID
                d = min(x - ex0, ex1 - x, y - ey0, ey1 - y)
                k = j * self.nx + i
                if d < EDGE_CLEARANCE + self.w / 2 + MARGIN:
                    for m in self.track.values():
                        m[k] = 1
                if d < EDGE_CLEARANCE + VIA_D / 2 + MARGIN:
                    self.via[k] = 1


def own_points(b, net, step=GRID):
    """(layer, x, y) points on every piece of the net's existing copper (tracks, vias, pads)."""
    pts = []
    for t in b.GetTracks():
        if t.GetNetname() != net:
            continue
        if t.GetClass() == "PCB_VIA":
            p = t.GetPosition()
            pts += [(L, _mm(p.x), _mm(p.y)) for L in ROUTE_LAYERS]
            continue
        L = t.GetLayerName()
        if L not in ROUTE_LAYERS:
            continue
        s, e = t.GetStart(), t.GetEnd()
        ax, ay, bx, by = _mm(s.x), _mm(s.y), _mm(e.x), _mm(e.y)
        n = max(1, int(math.hypot(bx - ax, by - ay) / step))
        pts += [(L, ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n + 1)]
    return pts


def pad_points(b, pad):
    p = pad.GetPosition()
    return [(L, _mm(p.x), _mm(p.y)) for L in ROUTE_LAYERS if pad.IsOnLayer(b.GetLayerID(L))]


def astar(b, net, starts, goals, to_plane=False):
    """Search from any of ``starts`` to any of ``goals`` (or, for a plane net, to any cell where a via fits, at least
    JOG_MIN from the start). Returns (cells, grid, plane_via) or None."""
    pts = [(st[1], st[2]) for st in starts + goals]
    x0, y0 = min(p[0] for p in pts) - WINDOW, min(p[1] for p in pts) - WINDOW
    x1, y1 = max(p[0] for p in pts) + WINDOW, max(p[1] for p in pts) + WINDOW
    g = Grid(b, net, x0, y0, x1, y1)
    Ls = list(ROUTE_LAYERS)
    goal = {(Ls.index(L),) + g.ij(x, y) for L, x, y in goals}
    sample = sorted({(x, y) for _, x, y in goals})[:: max(1, len(goals) // 60)] or [(0, 0)]
    sx, sy = starts[0][1], starts[0][2]

    def h(i, j):
        if to_plane:
            return 0.0
        x, y = g.xy(i, j)
        best = math.inf
        for gx, gy in sample:
            dx, dy = abs(x - gx), abs(y - gy)
            best = min(best, max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy))
        return best

    def plane_ok(li, i, j):
        if not to_plane or not g.inside(i, j):
            return False
        k = j * g.nx + i
        if g.via[k] or any(g.track[L][k] for L in Ls):
            return False
        x, y = g.xy(i, j)
        return math.hypot(x - sx, y - sy) >= JOG_MIN

    b_locked = net.startswith("L") or net == "+5V"
    heap, best, prev = [], {}, {}
    seq = 0
    for st in starts:
        L, x, y = st[:3]
        d0 = st[3] if len(st) > 3 else 8
        i, j = g.ij(x, y)
        s = (Ls.index(L), i, j, d0, RUNCAP if d0 != 8 else 0)
        best[s] = 0.0
        heapq.heappush(heap, (HW * h(i, j), seq, 0.0, s))
        seq += 1
    found, plane_via = None, False
    expansions = 0
    while heap:
        f, _, c, s = heapq.heappop(heap)
        if c > best.get(s, math.inf):
            continue
        li, i, j, d, run = s
        expansions += 1
        if expansions > 3_000_000:
            break
        if (li, i, j) in goal and (d == 8 or c > 0):
            found = s
            break
        if plane_ok(li, i, j) and d != 8:
            found, plane_via = s, True
            break
        k = j * g.nx + i
        lname = Ls[li]
        if lname == "B.Cu" and b_locked:
            continue            # a net with a fixed line joins it by a via onto the line, never along B.Cu
        for nd, (di, dj) in enumerate(DIRS):
            if d == 8:
                tc, nrun = 0.0, 1
            elif nd == d:
                tc, nrun = 0.0, min(run + 1, RUNCAP)
            else:
                turn = min((nd - d) % 8, (d - nd) % 8)
                if turn != 1 or run * STEP[d] < JOG_MIN:
                    continue
                tc, nrun = BEND, 1
            ni, nj = i + di, j + dj
            if not g.inside(ni, nj):
                continue
            nk = nj * g.nx + ni
            if g.track[lname][nk] and (li, ni, nj) not in goal:
                continue
            if di and dj and g.track[lname][j * g.nx + ni] and g.track[lname][nj * g.nx + i]:
                continue
            ns = (li, ni, nj, nd, nrun)
            nc = c + STEP[nd] * LAYER_COST[lname] + tc
            if nc < best.get(ns, math.inf):
                best[ns] = nc
                prev[ns] = s
                seq += 1
                heapq.heappush(heap, (nc + HW * h(ni, nj), seq, nc, ns))
        # layer change
        own_via = (i, j) in g.netvia
        if own_via or not g.via[k]:
            for lj in range(len(Ls)):
                if lj == li:
                    continue
                if not own_via and g.track[Ls[lj]][k] and (lj, i, j) not in goal:
                    continue
                if b_locked and Ls[lj] == "B.Cu" and (lj, i, j) not in goal:
                    continue
                ns = (lj, i, j, 8, 0)
                nc = c + (0.05 if own_via else VIA_COST)
                if nc < best.get(ns, math.inf):
                    best[ns] = nc
                    prev[ns] = s
                    seq += 1
                    heapq.heappush(heap, (nc + HW * h(i, j), seq, nc, ns))
    LAST['exp'] = expansions
    if found is None:
        return None
    path = [found]
    while path[-1] in prev:
        path.append(prev[path[-1]])
    path.reverse()
    return [(Ls[s[0]], s[1], s[2]) for s in path], g, plane_via


def segments(cells, g):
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


def add(b, net, segs, vias, width=None):
    n = b.GetNetsByName()[net]
    w = int(round((width or width_of(net)) * 1e6))
    for L, a, z in segs:
        t = pcbnew.PCB_TRACK(b)
        t.SetStart(pcbnew.VECTOR2I(int(round(a[0] * 1e6)), int(round(a[1] * 1e6))))
        t.SetEnd(pcbnew.VECTOR2I(int(round(z[0] * 1e6)), int(round(z[1] * 1e6))))
        t.SetWidth(w)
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


def net_pads(b, net):
    pads = [p for fp in b.GetFootprints() for p in fp.Pads() if p.GetNetname() == net]
    pads.sort(key=lambda p: (p.GetParentFootprint().GetReference(), int(p.GetNumber()) if p.GetNumber().isdigit()
                             else 999, p.GetPosition().x, p.GetPosition().y))
    # one entry per pad number (the EP's paste sub-pads share number 33): keep the biggest
    seen = {}
    for p in pads:
        key = (p.GetParentFootprint().GetReference(), p.GetNumber())
        if key not in seen or p.GetSize().x > seen[key].GetSize().x:
            seen[key] = p
    return list(seen.values())


def _uid(item):
    return item.m_Uuid.AsString()


def clusters(b, net):
    """The net's copper split into connected pieces (KiCad connectivity). Each piece: (items, touches_plane)."""
    b.BuildConnectivity()
    conn = b.GetConnectivity()
    items = [t for t in b.GetTracks() if t.GetNetname() == net] + net_pads(b, net)
    by_id = {_uid(i): i for i in items}
    seen, out = set(), []
    for it in sorted(items, key=lambda i: (i.GetClass(), i.GetPosition().x, i.GetPosition().y)):
        if _uid(it) in seen:
            continue
        group, todo = [], [it]
        seen.add(_uid(it))
        while todo:
            cur = todo.pop()
            group.append(cur)
            for o in conn.GetConnectedItems(cur):
                u = _uid(o)
                if u in by_id and u not in seen:
                    seen.add(u)
                    todo.append(by_id[u])
        plane = any(i.GetClass() == "PCB_VIA" or (i.GetClass() == "PAD" and i.HasHole()) for i in group)
        out.append((group, plane))
    return out


def points_of(b, group):
    pts = []
    for it in group:
        if it.GetClass() == "PAD":
            pts += pad_points(b, it)
        elif it.GetClass() == "PCB_VIA":
            p = it.GetPosition()
            pts += [(L, _mm(p.x), _mm(p.y)) for L in ROUTE_LAYERS]
        else:
            L = it.GetLayerName()
            if L not in ROUTE_LAYERS:
                continue
            s_, e = it.GetStart(), it.GetEnd()
            ax, ay, bx, by = _mm(s_.x), _mm(s_.y), _mm(e.x), _mm(e.y)
            n = max(1, int(math.hypot(bx - ax, by - ay) / GRID))
            pts += [(L, ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(n + 1)]
    return pts


def _commit(b, net, res, log, what):
    cells, g, plane_via = res
    segs, vias = segments(cells, g)
    if plane_via:
        vias.append(g.xy(cells[-1][1], cells[-1][2]))
    add(b, net, segs, vias)
    log.append(f"  {net} {what}: {len(segs)} seg, {len(vias)} via")


def _name(group):
    pads = [i for i in group if i.GetClass() == "PAD"]
    if pads:
        p = sorted(pads, key=lambda q: (q.GetParentFootprint().GetReference(), q.GetNumber()))[0]
        return f"{p.GetParentFootprint().GetReference()}.{p.GetNumber()}"
    return "copper"


STUB_TIPS = {}          # net -> [(layer, x, y, dir)] unused stub tips (routes start there, in the stub's direction)
STUB_BASE, STUB_STEP = 0.85, 0.30     # shortest stub keeps a via ring off its own pad; each nested one is longer


def _dir_index(dx, dy):
    return DIRS.index((int(round(dx)), int(round(dy))))


def add_stubs(b, log):
    """Fan-out (SKILL.md section 3 step 2): a straight, locked stub out of every chip pad, before any routing.
    Top/bottom sides (X pins + VDD/VSS): each side fans towards its targets; pins nearer the side's end in their
    fan direction get shorter stubs, so the diagonals nest without crossing. Right side (Y = rows): alternating
    lengths. Left side (control): alternating lengths with the via at the tip (the classic dog-bone escape)."""
    from netlist import line_x
    for ref in ("U1", "U2"):
        fp = b.FindFootprintByReference(ref)
        c = fp.GetPosition()
        cx, cy = _mm(c.x), _mm(c.y)
        pads = [p for p in fp.Pads() if p.GetNumber().isdigit() and p.GetNumber() != "33" and p.GetNetname()
                and not str(p.GetNetname()).startswith("unconnected")]
        sides = {}
        for p in pads:
            q = p.GetPosition()
            dx, dy = _mm(q.x) - cx, _mm(q.y) - cy
            side = ("R" if dx > 0 else "L") if abs(dx) > abs(dy) else ("B" if dy > 0 else "T")
            sides.setdefault(side, []).append(p)
        for side, ps in sorted(sides.items()):
            nx, ny = {"R": (1, 0), "L": (-1, 0), "T": (0, -1), "B": (0, 1)}[side]
            lengths = {}
            if side in "TB":
                fan = {}
                for p in ps:
                    net = str(p.GetNetname())
                    px = _mm(p.GetPosition().x)
                    if net.startswith("L") and net != "L31_CAPSLED":
                        n = int(net[1:3])
                        fan[p.GetNumber()] = -1 if line_x(n) < px - 0.3 else (1 if line_x(n) > px + 0.3 else 0)
                    else:
                        fan[p.GetNumber()] = -1 if px < cx else 1      # supply pins sit at the corner: fan outwards
                for p in ps:
                    px = _mm(p.GetPosition().x)
                    if fan[p.GetNumber()] == 0:
                        rank = len(ps)
                    else:
                        rank = sum(1 for o in ps if fan[o.GetNumber()] == fan[p.GetNumber()] and (_mm(o.GetPosition().x) - px) * fan[p.GetNumber()] > 0)
                    lengths[p.GetNumber()] = STUB_BASE + STUB_STEP * rank
            else:
                order = sorted(ps, key=lambda p: _mm(p.GetPosition().y))
                for k, p in enumerate(order):
                    lengths[p.GetNumber()] = STUB_BASE if int(p.GetNumber()) % 2 else STUB_BASE + 0.75
            for p in sorted(ps, key=lambda p: int(p.GetNumber())):
                net = str(p.GetNetname())
                q = p.GetPosition()
                px, py = _mm(q.x), _mm(q.y)
                if side == "L":
                    # dog-bone: the via must sit midway between two B.Cu lines (x = line_x + 0.625)
                    mids = sorted((line_x(n) - 0.625 for n in range(1, 32) if line_x(n) - 0.625 < px - STUB_BASE),
                                  reverse=True)
                    vx = mids[0] if int(p.GetNumber()) % 2 else mids[1]
                    L = px - vx
                    tx, ty = round(vx, 4), round(py, 4)
                    add(b, net, [("F.Cu", (px, py), (tx, ty))], [(tx, ty)], TRACK_W)
                    log.append(f"  stub {ref}.{p.GetNumber()} {net} L {L:.2f} +via")
                    continue
                if p.GetNumber() in ("1", "24"):
                    # supply corner pins: straight out, one 45-degree step outwards, via between the lines
                    vx = max(line_x(n) - 0.625 for n in range(1, 32) if line_x(n) - 0.625 < px - 0.3)
                    a = (px, round(py + ny * STUB_BASE, 4))
                    d = px - vx
                    tx, ty = round(vx, 4), round(a[1] + ny * d, 4)
                    if net == "GND":
                        continue        # VSS joins the exposed pad inside the chip (GND stage)
                    add(b, net, [("F.Cu", (px, py), a), ("F.Cu", a, (tx, ty))], [(tx, ty)], TRACK_W)
                    log.append(f"  stub {ref}.{p.GetNumber()} {net} corner +via")
                    continue
                L = round(lengths[p.GetNumber()] / GRID) * GRID
                tx, ty = round(px + nx * L, 4), round(py + ny * L, 4)
                add(b, net, [("F.Cu", (px, py), (tx, ty))], [], TRACK_W)
                STUB_TIPS.setdefault(net, []).append(("F.Cu", tx, ty, _dir_index(nx, ny)))
                log.append(f"  stub {ref}.{p.GetNumber()} {net} {side} {L:.2f}")


def escape(b, net, pad, log):
    """Fan-out: a short stub from an SMD pad to a new via (the via must be at least JOG_MIN away)."""
    res = astar(b, net, pad_points(b, pad), [], to_plane=True)
    ref = f"{pad.GetParentFootprint().GetReference()}.{pad.GetNumber()}"
    if res is None:
        log.append(f"  FAIL escape {net} {ref}")
        return False
    _commit(b, net, res, log, f"escape {ref}")
    return True


def route_net(b, net, log):
    """Join the net's pieces until it is one (a plane net: until every piece reaches the plane)."""
    fails = []
    plane_net = net in PLANE_NETS
    for _ in range(100):
        cl = clusters(b, net)
        if plane_net:
            todo = [c for c in cl if not c[1]]
        else:
            todo = cl if len(cl) > 1 else []
        todo = [c for c in todo if _name(c[0]) not in fails]
        if not todo:
            break
        tips = STUB_TIPS.get(net, [])
        starts = None
        for g_, _pl in todo:
            pts_ = {(round(x, 3), round(y, 3)) for L, x, y in points_of(b, g_) if L == "F.Cu"}
            hit = [t for t in tips if (round(t[1], 3), round(t[2], 3)) in pts_]
            if hit:
                group, starts = g_, [hit[0]]
                tips.remove(hit[0])
                break
        if starts is None:
            group = todo[0][0]
            starts = points_of(b, group)
        if plane_net:
            others = [p for g2, pl in cl if pl for p in points_of(b, g2)]
            res = astar(b, net, starts, others, to_plane=True)
        else:
            # nearest other piece
            sx = [(st[1], st[2]) for st in starts]
            best = None
            tipset = {(round(t[1], 3), round(t[2], 3)) for t in STUB_TIPS.get(net, [])}

            def has_tip(g2):
                return any((round(x, 3), round(y, 3)) in tipset for L, x, y in points_of(b, g2) if L == "F.Cu")
            cands = [g2 for g2, _pl in cl if g2 is not group]
            if any(not has_tip(g2) for g2 in cands):
                cands = [g2 for g2 in cands if not has_tip(g2)]   # never end on a stub tip (arrival is unconstrained)
            for g2 in cands:
                p2 = points_of(b, g2)
                d = min(math.hypot(x - x2, y - y2) for x, y in sx[::5] for _, x2, y2 in p2[::5])
                if best is None or d < best[0]:
                    best = (d, p2)
            res = astar(b, net, starts, best[1])
        if res is None:
            fails.append(_name(group))
            log.append(f"  FAIL {net} {_name(group)} (expansions {LAST.get('exp')})")
            continue
        _commit(b, net, res, log, _name(group))
    return fails


def remove_dangling_vias(b):
    """Delete vias and tracks that KiCad's DRC reports as dangling (via on one layer only, track end open), one
    round at a time until none are left; after each round DRC must show no new unconnected item, else the round
    is undone (SKILL.md section 5 step 9: KiCad connectivity, never a hand-made endpoint test)."""
    rpt = HERE / "drc_dangling.json"

    def drc():
        subprocess.run([KICAD_CLI, "pcb", "drc", "--refill-zones", "--format", "json", "-o", str(rpt), str(OUT)],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        return json.loads(rpt.read_text())

    total = 0
    for _ in range(10):
        r = drc()
        before = len(r.get("unconnected_items", []))
        hits = set()
        for v in r.get("violations", []):
            if v.get("type") in ("via_dangling", "track_dangling"):
                for it in v.get("items", []):
                    hits.add(it.get("uuid"))
        gone = [t for t in b.GetTracks() if t.m_Uuid.AsString() in hits]
        if not gone:
            break
        for t in gone:
            b.Remove(t)
        pcbnew.SaveBoard(str(OUT), b)
        if len(drc().get("unconnected_items", [])) > before:
            for t in gone:
                b.Add(t)
            pcbnew.SaveBoard(str(OUT), b)
            break
        total += len(gone)
    if rpt.exists():
        rpt.unlink()
    return total


def trim_lines(b):
    """Each fixed B.Cu line runs up from J3; cut its top end back to the highest via or track joint of its net
    on that line, so no open stub is left."""
    n = 0
    for t in list(b.GetTracks()):
        if t.GetClass() != "PCB_TRACK" or t.GetLayerName() != "B.Cu" or not t.IsLocked():
            continue
        net = str(t.GetNetname())
        if not net.startswith("L") and net != "+5V":
            continue
        s_, e = t.GetStart(), t.GetEnd()
        if s_.x != e.x:
            continue
        top, bot = (s_, e) if s_.y < e.y else (e, s_)
        tid = t.m_Uuid.AsString()
        ys = []
        for o in b.GetTracks():
            if o.m_Uuid.AsString() == tid or str(o.GetNetname()) != net:   # never `is`: pcbnew wraps anew
                continue
            if o.GetClass() != "PCB_VIA" and o.GetLayerName() != "B.Cu":
                continue            # only a via or B.Cu copper joins the line
            for p in ([o.GetPosition()] if o.GetClass() == "PCB_VIA" else [o.GetStart(), o.GetEnd()]):
                if abs(p.x - top.x) < 20000 and top.y <= p.y < bot.y:
                    ys.append(p.y)
        if not ys:
            b.Remove(t)
            n += 1
            continue
        newtop = pcbnew.VECTOR2I(top.x, min(ys))
        if s_.y < e.y:
            t.SetStart(newtop)
        else:
            t.SetEnd(newtop)
        n += 1
    return n


STAGES = None   # filled in main from the board's nets


def main():
    b = pcbnew.LoadBoard(str(SRC))
    nets = sorted(str(n) for n in b.GetNetsByName().keys() if str(n))
    lines = [n for n in nets if n.startswith("L") and n != "L31_CAPSLED"]
    rows = [n for n in lines if "_ROW" in n]
    taps = [n for n in lines if n not in rows]
    # each tap: the longest fan-out first, so it stays nearest its chip and the shorter ones nest outside it
    def reach(net):
        pad = next(p for p in net_pads(b, net) if p.GetParentFootprint().GetReference().startswith("U"))
        line = next(t for t in b.GetTracks() if t.GetNetname() == net and t.GetLayerName() == "B.Cu")
        return abs(pad.GetPosition().x - line.GetStart().x)      # innermost first: the stubs fix the nesting
    taps.sort(key=lambda n: (reach(n), n))
    order = [("stubs", []), ("taps", taps), ("rows", rows), ("GND", ["GND"]), ("bus", ["SDA", "SCL", "XRST"]),
             ("+3V3", ["+3V3"]), ("+5V", ["+5V"])]
    if len(sys.argv) > 1:
        order = [(s, ns) for s, ns in order if s in sys.argv[1:]]
    log, fails = [], {}
    for stage, ns in order:
        log.append(f"stage {stage}")
        LAYER_COST["In2.Cu"] = 3.0 if stage == "taps" else 1.0
        LAYER_COST["F.Cu"] = 3.0 if stage == "rows" else 1.0       # rows cross on In2, not in front of U2
        if stage == "stubs":
            add_stubs(b, log)
            continue
        if stage == "fanout":
            # control side of both chips first, pin by pin: each gets its own stub and via
            for ref in ("U1", "U2"):
                fp = b.FindFootprintByReference(ref)
                for pad in sorted((p for p in fp.Pads() if p.GetNumber().isdigit()), key=lambda p: int(p.GetNumber())):
                    if pad.GetNumber() in ("24", "25", "26", "27", "28", "31") and pad.GetNetname():
                        escape(b, str(pad.GetNetname()), pad, log)
            print("\n".join(l for l in log if "escape" in l or "FAIL" in l), flush=True)
            continue
        for net in ns:
            f = route_net(b, net, log)
            if f:
                fails[net] = f
        print("\n".join(log[-len(ns) * 3:]), flush=True)
    trimmed = trim_lines(b)
    log.append(f"trim: {trimmed} lines shortened to their topmost connection")
    filler = pcbnew.ZONE_FILLER(b)
    filler.Fill(b.Zones())
    pcbnew.SaveBoard(str(OUT), b)
    removed = remove_dangling_vias(b)
    log.append(f"cleanup: removed {removed} dangling vias")
    filler.Fill(b.Zones())
    pcbnew.SaveBoard(str(OUT), b)
    h = hashlib.sha256()
    for t in sorted((t.GetNetname(), t.GetLayerName(), t.GetStart().x, t.GetStart().y, t.GetEnd().x, t.GetEnd().y)
                    for t in b.GetTracks()):
        h.update(repr(t).encode())
    res = {"failed": fails, "tracks": sum(1 for t in b.GetTracks() if t.GetClass() == "PCB_TRACK"),
           "vias": sum(1 for t in b.GetTracks() if t.GetClass() == "PCB_VIA"), "copper_hash": h.hexdigest()}
    (HERE / "route_result.json").write_text(json.dumps(res, indent=1))
    (HERE / "route.log").write_text("\n".join(log) + "\n")
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
