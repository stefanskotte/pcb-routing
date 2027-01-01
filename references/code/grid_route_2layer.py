"""Copied from the pcb-routing skill (references/code/grid_route_lenice.py), adapted: two routing layers, keep-outs, inner outline.

Scripted 45-degree grid router (runs under KiCad's Python, pcbnew).

Based on ralice tools/boards/dropin_scripted.py (the owner's deterministic 45-degree grid A* router): eight
directions, a cost per bend and per via, exact clearances per net class, routing layers only, rip-up and re-route.
Same board in, same copper out: every order below is by name or position, and the search breaks ties by
insertion order.

The search and the clearance fields are in route_core_2layer.c (see its header), compiled with the system's cc into
~/.cache/amidoodle on first use and loaded through ctypes: KiCad's Python has no numpy, and a whole-board route in
pure Python would take days.

Clearance model.  A grid point is open to a track of net n when its distance to every other net's copper is at least
half the track width + the net's clearance + a margin; other copper counts its own clearance beyond the base 0.1 mm
(Clock copper 0.3 mm, the 0.5 mm test pads, the 0.25 mm board edge).  The margin covers the track between grid
points and depends on the step and on the copper (MARGIN_FIXED, MARGIN_ROUTED below).  A via point keeps
its ring clear on every routing layer, its drill HOLE_TO_HOLE from every other drill, and its ring off SMD pads.

Shape of the copper.  Every turn is 45 degrees and the run after a turn is at least MIN_RUN, so the router never
draws a jog, a kink, an acute or a 90-degree bend (trackgeom's rules).  A track starts and ends inside a pad, on a
via or on its own net's copper (a T joint), where the direction is free.
"""
from __future__ import annotations

import ctypes
import hashlib
import math
import subprocess
import time
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
CORE_SOURCE = HERE / "route_core_2layer.c"
CACHE = Path.home() / ".cache" / "grid-route"

STEP = 0.05                    # grid, mm
# Margins on the clearance, by step: between two grid points a track can come closer to other copper than at either
# point.  If both ends of a step of half length h are at least D from the copper's nearest point, the middle is at least
# sqrt(D^2 - h^2) from it, whatever the copper's shape.  With D = 0.15 mm (half a 0.1 mm track + 0.1 mm) that asks for
# 0.0021 mm on an orthogonal step (h = 0.025) and 0.0042 on a diagonal one (h = 0.0354), plus 0.001 for the distances'
# rounding to um; a larger D needs less.  Against the router's own copper an orthogonal step needs nothing: a grid point
# cannot project into the inside of an orthogonal unit step.
MARGIN_FIXED = (0.004, 0.006)      # (orthogonal, diagonal step), mm
MARGIN_ROUTED = (0.0, 0.006)
MARGIN = MARGIN_FIXED[1]           # the strictest, for points checked on their own
VIA_MARGIN = 0.002             # a via sits on a grid point: rounding only
REACH = 0.6                    # fields hold distances up to this past an obstacle's own extra (mm)
BASE_CLEARANCE = 0.1
BEND_COST = 1.0                # mm-equivalent per 45-degree bend
VIA_COST = 1.5                 # mm-equivalent per via
MIN_RUN = 0.51                 # mm after every turn: no jog (trackgeom JOG_MAX 0.5) can form; 0.5 exactly
                               # (10 steps) measured 0.49999 in float and counted as one (d12)
HEURISTIC_WEIGHT = 1.3           # weighted A*: 3x faster than 1.0 on this board, and more completed (runs d1, d1b)
AGAINST_GRAIN = 0.0            # extra cost per mm against a layer's preferred axis (LAYER_AXIS); 0: off
LAYER_AXIS = (0, 1, 2, 0)      # F.Cu none, In2.Cu horizontal, In3.Cu vertical, B.Cu none
COMPACT_MITRE = False          # off (owner, Addendum 2): every turn needs MIN_RUN since the last one, a 90 included
MIN_RUN_NETS = {}              # net -> its own MIN_RUN (route.py: 1.0 mm on the clocks, so no staircase can form)
PAIR_NEAR_UM = 120             # pair routing: beside the partner = within the clearance requirement plus this (um)
PAIR_PENALTY = 1.0             # pair routing: extra cost per mm of a point not beside the partner (1.0: double)
WINDOWS = ((3.0, 200_000), (10.0, 1_000_000), (30.0, 3_000_000))   # (margin mm, expansion cap)
# rip-up searches: rip and history costs make A* flood, so a stronger weight and larger caps (run d3: with the
# plain ones, nets routed before "failed" in rip-up on the cap alone)
RIP_WINDOWS = ((5.0, 2_000_000), (15.0, 8_000_000), (40.0, 20_000_000))
RIP_HEURISTIC_WEIGHT = 2.0
CLEAN_TRY = ((3.0, 200_000),)  # negotiation's quick clean attempt before a rip-mode route
ROUTE_LAYERS = ("F.Cu", "B.Cu")
EDGE_NET = 65533               # the board edge, as an obstacle "net"
NO_NET = 65534                 # pads with no net
VIA_IN_PAD_GAP = 0.05          # a via ring keeps this off any SMD pad


def _core():
    """The compiled route_core, rebuilt when its source changes."""
    source = CORE_SOURCE.read_bytes()
    lib = CACHE / f"route_core-{hashlib.sha256(source).hexdigest()[:16]}.dylib"
    if not lib.exists():
        CACHE.mkdir(parents=True, exist_ok=True)
        tmp = lib.with_suffix(".tmp")
        subprocess.run(["cc", "-O2", "-shared", "-fPIC", "-o", str(tmp), str(CORE_SOURCE)], check=True)
        tmp.rename(lib)
    c = ctypes.CDLL(str(lib))
    P, I, D = ctypes.c_void_p, ctypes.c_int, ctypes.c_double
    DP, IP = ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int)
    c.g_new.restype = P
    c.g_new.argtypes = [I, I, I, D]
    c.g_free.argtypes = [P]
    c.g_add_capsule.argtypes = [P, I, I, D, D, D, D, D, D, I, D]
    c.g_add_polygon.argtypes = [P, I, I, DP, I, D, I, D]
    c.g_add_edge.argtypes = [P, D, D, D, D, D, D, I, D]
    c.g_clear.argtypes = [P, I, I, I, I, I]
    c.g_novia_capsule.argtypes = [P, D, D, D, D, D]
    c.g_novia_polygon.argtypes = [P, DP, I, D]
    c.g_cells_polygon.argtypes = [P, I, DP, I, D, IP, I]
    c.g_seen.argtypes = [P, I, I, I, I, I]
    c.g_owner.argtypes = [P, I, I, I, I]
    c.g_hist_add.argtypes = [P, I, I, I, I, I]
    c.g_novia_at.argtypes = [P, I, I]
    c.g_seg_free.argtypes = [P, I, I, I, I, I, I, I, I, I, I, I, I]
    c.g_set_ripcost.argtypes = [P, I, D]
    c.g_hist_size.restype = ctypes.c_long
    c.g_hist_size.argtypes = [P]
    c.g_hist_get.argtypes = [P, ctypes.c_void_p]
    c.g_hist_set.argtypes = [P, ctypes.c_void_p]
    c.g_reach.argtypes = [P, I, I, I, IP, I, IP, I, DP, IP, I, I, I]
    c.g_search.argtypes = [P, I, I, I, I, I, I, I, IP, I, IP, I, IP, I, DP, IP, I, IP, IP, I, I, I]
    return c


def _darr(values):
    return (ctypes.c_double * len(values))(*values)


def _iarr(values):
    return (ctypes.c_int * max(1, len(values)))(*values)


def _mm(v):
    return v / 1e6


def poly_points(poly_set):
    """[(x, y) mm] of each outline of a SHAPE_POLY_SET."""
    out = []
    for k in range(poly_set.OutlineCount()):
        o = poly_set.Outline(k)
        out.append([(_mm(o.CPoint(i).x), _mm(o.CPoint(i).y)) for i in range(o.PointCount())])
    return out


def pad_polygons(pad, layer):
    ps = pcbnew.SHAPE_POLY_SET()
    pad.TransformShapeToPolygon(ps, layer, 0, pcbnew.FromMM(0.002), pcbnew.ERROR_OUTSIDE)
    return poly_points(ps)


def _flat(points):
    return [v for p in points for v in p]


class Router:
    """The board's fixed copper in the FIXED field, routed copper in ROUTED; route nets into it."""

    def __init__(self, board, rules, default_rule=(0.15, 0.1), via=(0.45, 0.2), hole_to_hole=0.25,
                 edge_clearance=0.25, corner_radius=3.0, log=print):
        self.b = board
        self.rules = rules                         # net name -> (width, clearance)
        self.default_rule = default_rule
        self.via_d, self.via_drill = via
        self.hole_to_hole = hole_to_hole
        self.log = log
        self.core = _core()
        bb = board.GetBoardEdgesBoundingBox()
        self.size = (_mm(bb.GetRight()), _mm(bb.GetBottom()))
        self.nx = int(math.ceil(self.size[0] / STEP)) + 1
        self.ny = int(math.ceil(self.size[1] / STEP)) + 1
        self.layer_ids = [board.GetLayerID(n) for n in ROUTE_LAYERS]
        self.lindex = {lid: k for k, lid in enumerate(self.layer_ids)}
        self.g = self.core.g_new(self.nx, self.ny, len(ROUTE_LAYERS), STEP)
        self.netcode = {}
        for name, net in board.GetNetsByName().items():
            self.netcode[str(name)] = net.GetNetCode()
        self.routed = {}                           # net -> {"segs": [(l, (i, j), (i, j))], "vias": [(i, j)]}
        self.buckets = {}                          # (bx, by) -> set of nets with routed copper there
        self._fixed(board, _mm(bb.GetLeft()), _mm(bb.GetTop()), corner_radius, edge_clearance)

    def close(self):
        if self.g:
            self.core.g_free(self.g)
            self.g = None

    # ---- rules ----------------------------------------------------------------------------------------------------
    def rule(self, net):
        return self.rules.get(net, self.default_rule)

    def extra(self, net):
        return max(0.0, self.rule(net)[1] - BASE_CLEARANCE)

    def net_id(self, name):
        code = self.netcode.get(name, 0)
        return code if code > 0 else NO_NET

    def reqs(self, net):
        """(track requirement without margin, via requirement), um, at the base clearance: see MARGIN_FIXED /
        MARGIN_ROUTED.  The net's own clearance beyond the base is `excess_um`; the search applies the larger of
        the two classes' clearances (route_core_2layer.c cellcost)."""
        w, _ = self.rule(net)
        rt = int(math.ceil((w / 2 + BASE_CLEARANCE) * 1000 - 1e-6))
        rv = int(math.ceil((self.via_d / 2 + BASE_CLEARANCE + VIA_MARGIN) * 1000))
        return rt, rv

    def excess_um(self, net):
        return int(round(self.extra(net) * 1000))

    def track_ok(self, net, k, a, b):
        """True if a track of `net` on layer index k from grid point a to b keeps its clearances (as the search)."""
        rt, _ = self.reqs(net)
        return self.core.g_seg_free(self.g, self.net_id(net), rt, *margins_um(), self.excess_um(net), k,
                                    a[0], a[1], b[0], b[1]) == 1

    # ---- fixed copper -------------------------------------------------------------------------------------------
    def _fixed(self, b, x0, y0, rc, edge_clearance):
        c, g = self.core, self.g
        c.g_add_edge(g, x0, y0, self.size[0], self.size[1], rc, edge_clearance - BASE_CLEARANCE, EDGE_NET, REACH)
        self.pads = []                             # (pad, net name, {layer index: [polygons]})
        hole_r = self.via_drill / 2 + self.hole_to_hole + VIA_MARGIN
        for fp in b.GetFootprints():
            for pad in fp.Pads():
                net = pad.GetNetname()
                nid = self.net_id(net) if pad.GetNetCode() > 0 else NO_NET
                own = 0.0
                polys = {}
                for k, lid in enumerate(self.layer_ids):
                    if not pad.IsOnLayer(lid):
                        continue
                    own = max(own, _mm(pad.GetOwnClearance(lid)))
                    polys[k] = pad_polygons(pad, lid)
                clr = max(self.rule(net)[1] if pad.GetNetCode() > 0 else BASE_CLEARANCE, own)
                extra = max(0.0, clr - BASE_CLEARANCE)
                for k, ps in polys.items():
                    for pts in ps:
                        c.g_add_polygon(g, 0, 1 << k, _darr(_flat(pts)), len(pts), extra, nid, REACH)
                if pad.HasHole():
                    p = pad.GetPosition()
                    r = _mm(max(pad.GetDrillSize().x, pad.GetDrillSize().y)) / 2
                    c.g_novia_capsule(g, _mm(p.x), _mm(p.y), _mm(p.x), _mm(p.y), r + hole_r)
                elif polys:
                    for ps in polys.values():
                        for pts in ps:
                            c.g_novia_polygon(g, _darr(_flat(pts)), len(pts), self.via_d / 2 + VIA_IN_PAD_GAP)
                if polys:
                    self.pads.append((pad, net, polys))
        self.fixed_vias = {}                       # net -> [(x, y)]
        self.heads = {}                            # net -> {(layer, i, j): direction} of its fixed tracks' open ends
        self.fixed_zones = {}                      # net -> [(layer index, points)]
        for t in b.GetTracks():
            net = t.GetNetname()
            nid = self.net_id(net)
            if t.Type() == pcbnew.PCB_VIA_T:
                p = t.GetPosition()
                x, y = _mm(p.x), _mm(p.y)
                c.g_add_capsule(g, 0, (1 << len(ROUTE_LAYERS)) - 1, x, y, x, y, _mm(t.GetWidth(pcbnew.F_Cu)) / 2,
                                self.extra(net), nid, REACH)
                c.g_novia_capsule(g, x, y, x, y, _mm(t.GetDrillValue()) / 2 + hole_r)
                self.fixed_vias.setdefault(net, []).append((x, y))
                continue
            k = self.lindex.get(t.GetLayer())
            if k is None:
                continue
            s, e = t.GetStart(), t.GetEnd()
            c.g_add_capsule(g, 0, 1 << k, _mm(s.x), _mm(s.y), _mm(e.x), _mm(e.y), _mm(t.GetWidth()) / 2,
                            self.extra(net), nid, REACH)
        for z in b.Zones():
            if z.GetIsRuleArea():
                self._keepout(z)
                continue
            for lid in z.GetLayerSet().CuStack():
                k = self.lindex.get(lid)
                if k is None:
                    continue
                net = z.GetNetname()
                for pts in poly_points(z.Outline()):
                    c.g_add_polygon(g, 0, 1 << k, _darr(_flat(pts)), len(pts), self.extra(net),
                                    self.net_id(net), REACH)
                    self.fixed_zones.setdefault(net, []).append((k, pts))

    def _keepout(self, z):
        """A rule area: copper of no net on its layers, and no via (this board's areas forbid both)."""
        for pts in poly_points(z.Outline()):
            for lid in z.GetLayerSet().CuStack():
                if z.GetDoNotAllowTracks() and lid in self.lindex:
                    self.core.g_add_polygon(self.g, 0, 1 << self.lindex[lid], _darr(_flat(pts)), len(pts), -BASE_CLEARANCE, EDGE_NET, REACH)
            if z.GetDoNotAllowVias():
                self.core.g_novia_polygon(self.g, _darr(_flat(pts)), len(pts), self.via_d / 2)

    def edges(self, lines, clearance):
        """Outline pieces inside the board's box (notch, latch cut-outs): [(ax, ay, bx, by)] mm."""
        for a in lines:
            self.core.g_add_capsule(self.g, 0, (1 << len(ROUTE_LAYERS)) - 1, *a, 0.0, clearance - BASE_CLEARANCE, EDGE_NET, REACH)
            self.core.g_novia_capsule(self.g, *a, self.via_d / 2 + clearance)

    def own_vias(self, net):
        """Grid points of the net's vias: routed and fan-out (rounded to the grid)."""
        rec = self.routed.get(net, {"vias": []})
        return sorted(set(map(tuple, rec["vias"])) | {self.ij(x, y) for x, y in self.fixed_vias.get(net, [])})

    def history_bytes(self):
        """The negotiation history grid (uint16 per layer and grid point), raw."""
        n = self.core.g_hist_size(self.g)
        buf = (ctypes.c_uint16 * n)()
        self.core.g_hist_get(self.g, buf)
        return bytes(buf)

    def set_history(self, data):
        n = self.core.g_hist_size(self.g)
        if len(data) != 2 * n:
            raise SystemExit(f"history grid of {len(data)} bytes, this board's has {2 * n}")
        buf = (ctypes.c_uint16 * n).from_buffer_copy(data)
        self.core.g_hist_set(self.g, buf)

    def forbid_vias(self, box):
        """No new via in the box (x0, y0, x1, y1) mm."""
        x0, y0, x1, y1 = box
        xs = [x0, x1, x1, x0]
        ys = [y0, y0, y1, y1]
        self.core.g_novia_polygon(self.g, _darr([v for p in zip(xs, ys) for v in p]), 4, VIA_MARGIN)

    # ---- cells ---------------------------------------------------------------------------------------------------
    def cells_in(self, k, pts, inflate=-0.01):
        n = 4096
        while True:
            buf = (ctypes.c_int * (3 * n))()
            got = self.core.g_cells_polygon(self.g, k, _darr(_flat(pts)), len(pts), inflate, buf, n)
            if got <= n:
                return [(buf[3 * q], buf[3 * q + 1], buf[3 * q + 2]) for q in range(got)]
            n = got

    def ij(self, x, y):
        return int(round(x / STEP)), int(round(y / STEP))

    def xy(self, i, j):
        return round(i * STEP, 6), round(j * STEP, 6)

    # ---- routed copper -------------------------------------------------------------------------------------------
    def _seg_cells(self, k, a, b):
        (i0, j0), (i1, j1) = a, b
        n = max(abs(i1 - i0), abs(j1 - j0))
        if n == 0:
            return [(k, i0, j0)]
        di, dj = (i1 - i0) // n, (j1 - j0) // n
        return [(k, i0 + di * m, j0 + dj * m) for m in range(n + 1)]

    def _add_routed_field(self, net, segs, vias):
        c, g = self.core, self.g
        w = self.rule(net)[0]
        nid, extra = self.net_id(net), self.extra(net)
        for k, a, b in segs:
            (xa, ya), (xb, yb) = self.xy(*a), self.xy(*b)
            c.g_add_capsule(g, 1, 1 << k, xa, ya, xb, yb, w / 2, extra, nid, REACH)
        for i, j in vias:
            x, y = self.xy(i, j)
            c.g_add_capsule(g, 1, (1 << len(ROUTE_LAYERS)) - 1, x, y, x, y, self.via_d / 2, extra, nid, REACH)

    def _bucket_keys(self, segs, vias, pad=2.0):
        keys = set()
        for _, a, b in segs:
            (xa, ya), (xb, yb) = self.xy(*a), self.xy(*b)
            for bx in range(int((min(xa, xb) - pad) // 4), int((max(xa, xb) + pad) // 4) + 1):
                for by in range(int((min(ya, yb) - pad) // 4), int((max(ya, yb) + pad) // 4) + 1):
                    keys.add((bx, by))
        for i, j in vias:
            x, y = self.xy(i, j)
            for bx in range(int((x - pad) // 4), int((x + pad) // 4) + 1):
                for by in range(int((y - pad) // 4), int((y + pad) // 4) + 1):
                    keys.add((bx, by))
        return keys

    def add_routed(self, net, segs, vias):
        rec = self.routed.setdefault(net, {"segs": [], "vias": []})
        rec["segs"] += segs
        rec["vias"] += vias
        self._add_routed_field(net, segs, vias)
        for key in self._bucket_keys(segs, vias):
            self.buckets.setdefault(key, set()).add(net)

    def rip(self, nets):
        """Remove the routed copper of `nets` and rebuild the ROUTED field where it was."""
        box = None
        for net in sorted(nets):
            rec = self.routed.pop(net, None)
            if not rec:
                continue
            for key in self._bucket_keys(rec["segs"], rec["vias"]):
                self.buckets.get(key, set()).discard(net)
            for _, a, b in rec["segs"]:
                for i, j in (a, b):
                    box = (i, j, i, j) if box is None else (min(box[0], i), min(box[1], j), max(box[2], i),
                                                            max(box[3], j))
            for i, j in rec["vias"]:
                box = (i, j, i, j) if box is None else (min(box[0], i), min(box[1], j), max(box[2], i), max(box[3], j))
        if box is None:
            return
        pad = int(math.ceil((REACH + 1.0) / STEP))
        i0, j0, i1, j1 = box[0] - pad, box[1] - pad, box[2] + pad, box[3] + pad
        self.core.g_clear(self.g, 1, i0, j0, i1, j1)
        # re-add every routed item near the cleared box (they write only where they reach)
        x0, y0, x1, y1 = i0 * STEP - 2, j0 * STEP - 2, i1 * STEP + 2, j1 * STEP + 2
        near = set()
        for bx in range(int(x0 // 4), int(x1 // 4) + 1):
            for by in range(int(y0 // 4), int(y1 // 4) + 1):
                near |= self.buckets.get((bx, by), set())
        for net in sorted(near):
            rec = self.routed[net]
            segs = [s for s in rec["segs"] if self._seg_near(s, x0, y0, x1, y1)]
            vias = [v for v in rec["vias"] if x0 <= v[0] * STEP <= x1 and y0 <= v[1] * STEP <= y1]
            self._add_routed_field(net, segs, vias)

    def _seg_near(self, s, x0, y0, x1, y1):
        (xa, ya), (xb, yb) = self.xy(*s[1]), self.xy(*s[2])
        return not (max(xa, xb) < x0 or min(xa, xb) > x1 or max(ya, yb) < y0 or min(ya, yb) > y1)

    # ---- nets ----------------------------------------------------------------------------------------------------
    def pad_cells(self, pad_index):
        cache = self.__dict__.setdefault("_pad_cells", {})
        if pad_index not in cache:
            _, _, polys = self.pads[pad_index]
            cells = []
            for k, ps in sorted(polys.items()):
                for pts in ps:
                    cells += self.cells_in(k, pts)
            if not cells:                          # a pad too small for a grid point inside: its nearest
                pad = self.pads[pad_index][0]
                p = pad.GetPosition()
                i, j = self.ij(_mm(p.x), _mm(p.y))
                cells = [(k, i, j) for k in sorted(polys)]
            cache[pad_index] = cells
        return cache[pad_index]

    def search(self, net, sources, goals, aims, span, window, cap, rip=0.0, hist=0.0, bend=BEND_COST,
               layers=None, weight=None, partner=None, via=None):
        """A* from `sources` to `goals` (cells), aiming at `aims` (i, j), in the box round `span` (i, j) points
        plus `window` mm.  `partner`: pair routing, the net whose routed copper this one should run beside (points
        not beside it cost PAIR_PENALTY more per mm); `via`: the via cost for this search (default VIA_COST).
        Returns (length or error code, expansions, path or None)."""
        rt, rv = self.reqs(net)
        xs = [a[0] for a in span]
        ys = [a[1] for a in span]
        m = int(window / STEP)
        x0, y0, x1, y1 = min(xs) - m, min(ys) - m, max(xs) + m, max(ys) + m
        hd = self.heads.get(net, {})
        code = lambda c: (c[0] + 256 * (1 + hd[tuple(c)]) if tuple(c) in hd else c[0], c[1], c[2])
        src = _iarr([v for c in sources for v in (code(c) if hd else c)])
        gl = _iarr([v for c in goals for v in (code(c) if hd else c)])
        hp = _iarr([v for a in aims for v in a])
        run = MIN_RUN_NETS.get(net, MIN_RUN)
        kmin_o = int(math.ceil(run / STEP - 1e-9))
        kmin_d = int(math.ceil(run / (STEP * math.sqrt(2)) - 1e-9))
        lmask = (1 << len(ROUTE_LAYERS)) - 1 if layers is None else layers
        w = self.rule(net)[0]
        ch_o = int(math.ceil((w + 0.01) / STEP)) if COMPACT_MITRE else 0
        ch_d = int(math.ceil((w + 0.01) / (STEP * math.sqrt(2)))) if COMPACT_MITRE else 0
        pair = [-1, 0, 0.0]
        if partner is not None:
            pair = [self.net_id(partner), rt + PAIR_NEAR_UM, PAIR_PENALTY]
        prm = _darr([bend, VIA_COST if via is None else via, weight or HEURISTIC_WEIGHT, rip, hist, cap, kmin_o,
                     kmin_d, lmask, AGAINST_GRAIN, *LAYER_AXIS, ch_o, ch_d, *margins_um(), *pair])
        outmax = 200_000
        out = (ctypes.c_int * (3 * outmax))()
        stats = (ctypes.c_int * 2)()
        own = self.own_vias(net)
        ov = _iarr([v for p in own for v in p])
        ovr = int(math.ceil((self.via_drill + self.hole_to_hole + VIA_MARGIN) / STEP))
        n = self.core.g_search(self.g, self.net_id(net), rt, rv, x0, y0, x1, y1, src, len(sources), gl,
                               len(goals), hp, len(aims), prm, out, outmax, stats, ov, len(own), ovr,
                               self.excess_um(net))
        if n < 0:
            return n, stats[0], None
        return n, stats[0], [(out[3 * q], out[3 * q + 1], out[3 * q + 2]) for q in range(n)]


    def reach(self, net, sources, goals, layers=None):
        """False if no clean search can join `sources` and `goals`, whatever its window (a flood fill, no turning rules)."""
        rt, rv = self.reqs(net)
        own = self.own_vias(net)
        prm = _darr([0] * 8 + [(1 << len(ROUTE_LAYERS)) - 1 if layers is None else layers] + [0] * 7 + margins_um())
        ovr = int(math.ceil((self.via_drill + self.hole_to_hole + VIA_MARGIN) / STEP))
        return bool(self.core.g_reach(self.g, self.net_id(net), rt, rv, _iarr([v for c in sources for v in c]), len(sources),
                                      _iarr([v for c in goals for v in c]), len(goals), prm,
                                      _iarr([v for p in own for v in p]), len(own), ovr, self.excess_um(net)))


def margins_um():
    return [int(round(m * 1000)) for m in MARGIN_FIXED + MARGIN_ROUTED]


def path_to_copper(path, existing=()):
    """Grid path [(layer, i, j)] -> segments [(layer, (i, j), (i, j))] merged per straight run, vias [(i, j)];
    no new via where the net has one already (`existing`)."""
    existing = set(existing)
    segs, vias = [], []
    run = [path[0]]

    def flush():
        if len(run) > 1:
            segs.append((run[0][0], run[0][1:], run[-1][1:]))

    def direction(a, b):
        di, dj = b[1] - a[1], b[2] - a[2]
        n = max(abs(di), abs(dj))
        return (di // n, dj // n) if n else (0, 0)

    for c in path[1:]:
        p = run[-1]
        if c[0] != p[0]:
            if tuple(c[1:]) not in existing and tuple(c[1:]) not in vias:
                vias.append(tuple(c[1:]))
            flush()
            run = [c]
            continue
        if len(run) >= 2 and direction(run[-2], p) != direction(p, c):
            flush()
            run = [p]
        run.append(c)
    flush()
    return segs, vias


# ---- nets and connections ------------------------------------------------------------------------------------------

class NetPlan:
    """A net's clusters of copper already joined (pads, and the fan-out vias and pours on them)."""

    def __init__(self, router, net, pad_indices):
        self.net = net
        b = router.b
        conn = b.GetConnectivity()
        index_of = {router.pads[k][0].m_Uuid.AsString(): k for k in pad_indices}
        parent = {k: k for k in pad_indices}

        def find(k):
            while parent[k] != k:
                parent[k] = parent[parent[k]]
                k = parent[k]
            return k
        extra = {k: {"vias": [], "zones": []} for k in pad_indices}
        via_xy = set(router.fixed_vias.get(net, []))
        for k in pad_indices:
            pad = router.pads[k][0]
            for item in conn.GetConnectedItems(pad):
                uid = item.m_Uuid.AsString()
                if uid in index_of:
                    a, c = find(k), find(index_of[uid])
                    if a != c:
                        parent[max(a, c)] = min(a, c)
                elif item.Type() == pcbnew.PCB_VIA_T:
                    p = item.GetPosition()
                    xy = (_mm(p.x), _mm(p.y))
                    if xy in via_xy:
                        extra[k]["vias"].append(xy)
                elif item.Type() == pcbnew.PCB_ZONE_T:
                    for lid in item.GetLayerSet().CuStack():
                        li = router.lindex.get(lid)
                        if li is not None:
                            for pts in poly_points(item.Outline()):
                                extra[k]["zones"].append((li, pts))
        groups = {}
        for k in sorted(pad_indices):
            groups.setdefault(find(k), []).append(k)
        self.clusters = []
        for root in sorted(groups):
            members = groups[root]
            vias = sorted({v for k in members for v in extra[k]["vias"]})
            # sorted: GetConnectedItems gives no order guarantee, and the cell order feeds the search's tie-break
            zones = sorted({(li, tuple(map(tuple, pts))) for k in members for li, pts in extra[k]["zones"]})
            self.clusters.append({"pads": members, "vias": vias, "zones": zones, "ends": []})
        self.open_ends(router, b, pad_indices)

    def open_ends(self, router, b, pad_indices):
        """Fixed tracks: pads joined by them become one cluster, and a cluster with open track ends goes on from those only."""
        code = b.FindNet(self.net).GetNetCode()
        tracks = [t for t in b.GetTracks() if t.GetNetCode() == code]
        if not any(t.Type() == pcbnew.PCB_TRACE_T for t in tracks):
            return
        node, up = {}, {}

        def top(n):
            up.setdefault(n, n)
            while up[n] != n:
                n = up[n]
            return n

        def join(a, c):
            up[top(a)] = top(c)
        xy = lambda p: router.ij(_mm(p.x), _mm(p.y))
        lays = list(router.lindex.items())
        for t in tracks:
            if t.Type() == pcbnew.PCB_VIA_T:
                for _, k in lays:
                    join((k, *xy(t.GetPosition())), ("via", *xy(t.GetPosition())))
            elif t.GetLayer() in router.lindex:
                k, a, c = router.lindex[t.GetLayer()], xy(t.GetStart()), xy(t.GetEnd())
                join((k, *a), (k, *c))
                for p, q in ((a, c), (c, a)):
                    node.setdefault((k, *p), []).append(q)
        inside = set()
        for ci, cl in enumerate(self.clusters):
            for pk in cl["pads"]:
                pad = router.pads[pk][0]
                join(("cluster", ci), ("cluster", ci))
                for k, i, j in node:
                    x, y = router.xy(i, j)
                    if any(router.lindex.get(lid) == k for lid in pad.GetLayerSet().CuStack()) and pad.HitTest(pcbnew.VECTOR2I(pcbnew.FromMM(float(x)), pcbnew.FromMM(float(y)))):
                        join((k, i, j), ("cluster", ci))
                        inside.add((k, i, j))
                for t in tracks:
                    if t.Type() == pcbnew.PCB_VIA_T and pad.HitTest(t.GetPosition()):
                        join(("via", *xy(t.GetPosition())), ("cluster", ci))
        ends = {}
        for (k, i, j), far in sorted(node.items()):
            if len(far) > 1 or (k, i, j) in inside or ("via", i, j) in up:
                continue
            di, dj = i - far[0][0], j - far[0][1]
            d = _STEPS.index(((di > 0) - (di < 0), (dj > 0) - (dj < 0)))
            router.heads.setdefault(self.net, {})[(k, i, j)] = d
            ends.setdefault(top((k, i, j)), []).append((k, i, j))
        merged = {}
        for ci, cl in enumerate(self.clusters):
            m = merged.setdefault(top(("cluster", ci)), {"pads": [], "vias": [], "zones": [], "ends": []})
            for key in ("pads", "vias", "zones"):
                m[key] += cl[key]
        for root, m in merged.items():
            m["ends"] = sorted(ends.get(root, []))
            m["vias"] = sorted(set(m["vias"]) | {v for v in router.fixed_vias.get(self.net, []) if ("via", *router.ij(*v)) in up and top(("via", *router.ij(*v))) == root})
        self.clusters = sorted(merged.values(), key=lambda m: m["pads"][0])


def cluster_cells(router, cl):
    if cl.get("ends"):
        return list(cl["ends"])
    cells = []
    for k in cl["pads"]:
        cells += router.pad_cells(k)
    for x, y in cl["vias"]:
        i, j = router.ij(x, y)
        cells += [(k, i, j) for k in range(len(ROUTE_LAYERS))]
    seen = set()
    for li, pts in cl["zones"]:
        key = (li, tuple(pts))
        if key not in seen:
            seen.add(key)
            cells += router.cells_in(li, pts)
    return cells


def cluster_aims(router, cl):
    if cl.get("ends"):
        return sorted({(i, j) for _, i, j in cl["ends"]})
    out = []
    for k in cl["pads"]:
        p = router.pads[k][0].GetPosition()
        out.append(router.ij(_mm(p.x), _mm(p.y)))
    for x, y in cl["vias"]:
        out.append(router.ij(x, y))
    return sorted(set(out))


def route_net(router, plan, rip=0.0, hist=0.0, log=None, windows=None, reverse=True, layers=None, partner=None,
              via=None, weight=None):
    """Connect the clusters of `plan`, nearest first (Prim).  Adds the copper to the router.  `layers` (a mask of
    ROUTE_LAYERS), `partner`, `via` and `weight` (the heuristic weight) go to every search (Router.search).
    Returns {"made": connections made, "failed": [cluster indices not joined], "expansions": n,
    "paths": [grid paths]}."""
    net = plan.net
    clusters = plan.clusters
    if len(clusters) < 2:
        return {"made": 0, "failed": [], "expansions": 0, "paths": []}
    tree_cells = list(cluster_cells(router, clusters[0]))
    tree_pts = list(cluster_aims(router, clusters[0]))
    rest = list(range(1, len(clusters)))
    made, failed, expansions, paths = 0, [], 0, []
    stuck = []
    while rest:
        # nearest remaining cluster to the tree (ties: lowest index)
        def dist(ci):
            aims = cluster_aims(router, clusters[ci])
            return min(max(abs(a[0] - t[0]), abs(a[1] - t[1])) for a in aims for t in tree_pts)
        ci = min(rest, key=lambda c: (dist(c), c))
        rest.remove(ci)
        cl = clusters[ci]
        goals = cluster_cells(router, cl)
        aims = cluster_aims(router, cl)
        near = min(tree_pts, key=lambda t: (min(max(abs(a[0] - t[0]), abs(a[1] - t[1])) for a in aims), t))
        span = aims + [near]
        path, way = None, True
        for first, (window, cap) in enumerate(windows or (RIP_WINDOWS if rip else WINDOWS)):
            if first == 1 and not rip:
                way = router.reach(net, tree_cells, goals, layers)      # one look at the whole board saves the dearer windows
                if not way:
                    break
            n, exp, path = router.search(net, tree_cells, goals, aims, span, window, cap, rip=rip, hist=hist,
                                         weight=RIP_HEURISTIC_WEIGHT if rip else weight, layers=layers,
                                         partner=partner, via=via)
            expansions += exp
            if path is not None:
                break
        if path is None and reverse and way:
            # the other way round: out of the target (a pad boxed in by its neighbours is easy to leave and
            # hard to enter, since the search must arrive already straight), to any point of the tree
            near_tree = sorted(set(tree_pts), key=lambda t: (min(max(abs(a[0] - t[0]), abs(a[1] - t[1]))
                                                                 for a in aims), t))[:32]
            for window, cap in (windows or (RIP_WINDOWS if rip else WINDOWS)):
                n, exp, path = router.search(net, goals, tree_cells, near_tree, aims + near_tree[:1], window, cap,
                                             rip=rip, hist=hist, weight=RIP_HEURISTIC_WEIGHT if rip else weight,
                                             layers=layers, partner=partner, via=via)
                expansions += exp
                if path is not None:
                    break
        if path is None:
            failed.append(ci)
            continue
        segs, vias = path_to_copper(path, router.own_vias(net))
        paths.append(path)
        router.add_routed(net, segs, vias)
        for k, a, b in segs:
            tree_cells += router._seg_cells(k, a, b)
            tree_pts += [a, b]
        for i, j in vias:
            tree_cells += [(k, i, j) for k in range(len(ROUTE_LAYERS))]
        tree_cells += goals
        tree_pts += aims
        made += 1
        if failed and not rest:
            # the tree grew: try the failed clusters once more
            rest, failed = failed, []
            stuck.append(len(rest))
            if len(stuck) > 1 and stuck[-1] >= stuck[-2]:
                failed, rest = rest, []
    return {"made": made, "failed": failed, "expansions": expansions, "paths": paths}


# ---- pair routing (task 5R11): the TMDS lines, each pair's two lines together -------------------------------------
# Not a coupled search (controller ruling 5R11): the first line is routed alone, the second right after it with a
# cost on every point not beside the first (PAIR_PENALTY) and on the first's layers.  A skew over the limit is taken
# out with 45-degree bumps on the shorter line (lengthen_line); the pair rule (same layers, same via count, skew) is
# then checked.  route_pair makes up to len(PAIR_TRIES) tries a pair, route_pairs up to PAIR_STAGE_TRIES pair orders
# a stage, and each keeps the best.

PAIR_VIA_COST = 6.0            # mm-equivalent per via while routing a pair: fewer vias, fewer chances to differ
PAIR_WINDOWS = ((3.0, 1_000_000), (10.0, 4_000_000))   # the second line's search beside the first: every point off
                               # the first costs more, so it expands more; past these caps it is routed plainly
BUMP_MAX_HEIGHT = 3.0          # mm: the tallest bump lengthen_line draws
BUMP_LONG_RUN = 1.02           # mm: a bump's top, sides and the runs either side of it, over trackgeom STAIR_SEG_MAX
                               # (1 mm), so its chamfers (MIN_RUN) never stand two in a row: no staircase
_STEPS = ((1, 0), (1, 1), (0, 1), (-1, 1), (-1, 0), (-1, -1), (0, -1), (1, -1))   # route_core_2layer.c DX, DY


def line_metrics(rec, extra=None):
    """(sorted layer indices, vias, length mm) of routed copper `rec`, plus `extra` = (layers, vias, length) of
    the net's fixed copper (fan-out)."""
    layers = {k for k, _, _ in rec["segs"]} if rec else set()
    vias = len(rec["vias"]) if rec else 0
    length = copper_length(rec) if rec else 0.0
    if extra:
        layers |= set(extra[0])
        vias += extra[1]
        length += extra[2]
    return sorted(layers), vias, length


def pair_faults(router, p_net, n_net, skew_max, extra=None):
    """The pair rule on routed copper: [] when both lines are routed on the same layers with the same via count and
    at most `skew_max` mm apart; else the faults, as strings."""
    extra = extra or {}
    mp = line_metrics(router.routed.get(p_net), extra.get(p_net))
    mn = line_metrics(router.routed.get(n_net), extra.get(n_net))
    out = []
    if mp[0] != mn[0]:
        out.append(f"layers {mp[0]} / {mn[0]}")
    if mp[1] != mn[1]:
        out.append(f"vias {mp[1]} / {mn[1]}")
    if abs(mp[2] - mn[2]) > skew_max + 1e-9:
        out.append(f"skew {abs(mp[2] - mn[2]):.2f} mm")
    return out


def _bump(start, d, side, c, h, t):
    """The points of one bump on a straight run in direction d (0-7) from grid point `start`: 45 degrees out,
    out by h steps, 45 degrees along, t steps, and back the same way to the run's line.  Every turn is 45 degrees."""
    legs = ((d + side, c), (d + 2 * side, h), (d + side, c), (d, t), (d - side, c), (d - 2 * side, h), (d - side, c))
    pts = [start]
    for dd, n in legs:
        dx, dy = _STEPS[dd % 8]
        pts.append((pts[-1][0] + dx * n, pts[-1][1] + dy * n))
    return pts


def _poly_len(pts):
    return sum(_octile(a, b) for a, b in zip(pts, pts[1:]))


def lengthen_line(router, net, need, max_bumps=12):
    """Add at least `need` mm to `net`'s routed copper with 45-degree bumps on its longest straight segments, each
    bump clear of other copper (Router.track_ok) and the runs between turns at least the net's MIN_RUN.
    Returns the length added (0 when no bump fits)."""
    rec = router.routed.get(net)
    if not rec or need <= 0:
        return 0.0
    def steps(length):          # (orthogonal, diagonal) grid steps for a run of at least `length` mm
        return (int(math.ceil(length / STEP - 1e-9)), int(math.ceil(length / (STEP * math.sqrt(2)) - 1e-9)))
    kmin = steps(MIN_RUN_NETS.get(net, MIN_RUN))
    klong = steps(max(BUMP_LONG_RUN, MIN_RUN_NETS.get(net, MIN_RUN)))
    hmax = int(BUMP_MAX_HEIGHT / STEP)
    segs = list(rec["segs"])
    added = 0.0
    for _ in range(max_bumps):
        if added >= need - 1e-9:
            break
        best = None
        for idx in sorted(range(len(segs)), key=lambda q: (-_octile(segs[q][1], segs[q][2]), segs[q])):
            k, a, b = segs[idx]
            d = _dir(a, b)
            if d is None:
                continue
            n = max(abs(b[0] - a[0]), abs(b[1] - a[1]))
            margin = klong[d & 1]
            for side in (1, -1):
                c = kmin[(d + side) & 1]
                t = klong[d & 1]
                h0 = klong[(d + 2 * side) & 1]
                # the height that adds what is still needed (or the tallest), then lower ones while none fits
                h_need = hmax
                for h in range(h0, hmax + 1):
                    probe = _bump((0, 0), d, side, c, h, t)
                    if _poly_len(probe) - _octile(probe[0], probe[-1]) >= need - added - 1e-9:
                        h_need = h
                        break
                for h in range(h_need, h0 - 1, -1):
                    probe = _bump((0, 0), d, side, c, h, t)
                    span = max(abs(probe[-1][0]), abs(probe[-1][1]))
                    if n < span + 2 * margin:
                        break
                    gain = _poly_len(probe) - _octile(probe[0], probe[-1])
                    dx, dy = _STEPS[d]
                    # centred on the segment, so the runs before and after are equal and at least `margin`
                    off = (n - span) // 2
                    start = (a[0] + dx * off, a[1] + dy * off)
                    pts = _bump(start, d, side, c, h, t)
                    if all(router.track_ok(net, k, p, q) for p, q in zip(pts, pts[1:])):
                        best = (idx, k, a, b, pts, gain)
                        break
                if best:
                    break
            if best:
                break
        if not best:
            break
        idx, k, a, b, pts, gain = best
        new = [(k, a, pts[0])] + [(k, p, q) for p, q in zip(pts, pts[1:])] + [(k, pts[-1], b)]
        segs[idx:idx + 1] = new
        added += gain
    if added:
        vias = list(rec["vias"])
        router.rip([net])
        router.add_routed(net, segs, vias)
    return added


def beside_share(router, net, other, reach=None):
    """Share of `net`'s routed length (sampled every 0.1 mm) within `reach` mm (default: the pair's beside
    distance, centre to centre) of `other`'s routed copper on the same layer."""
    a, b = router.routed.get(net), router.routed.get(other)
    if not a or not b:
        return 0.0
    if reach is None:
        reach = (router.rule(net)[0] + router.rule(other)[0]) / 2 + BASE_CLEARANCE + PAIR_NEAR_UM / 1000 + 0.05

    def samples(rec):
        out = []
        for k, p, q in rec["segs"]:
            (xa, ya), (xb, yb) = router.xy(*p), router.xy(*q)
            n = max(1, int(math.hypot(xb - xa, yb - ya) / 0.1))
            out += [(k, xa + (xb - xa) * t / n, ya + (yb - ya) * t / n) for t in range(n + 1)]
        return out
    theirs = {}
    for k, x, y in samples(b):
        theirs.setdefault((k, int(x // 1), int(y // 1)), []).append((x, y))
    mine = samples(a)
    near = 0
    for k, x, y in mine:
        cands = [p for dx in (-1, 0, 1) for dy in (-1, 0, 1) for p in theirs.get((k, int(x // 1) + dx, int(y // 1) + dy), ())]
        if any(math.hypot(x - u, y - v) <= reach for u, v in cands):
            near += 1
    return near / len(mine)


class _SubPlan:
    """A NetPlan made of chosen clusters (route_pair's short and long links)."""

    def __init__(self, net, clusters):
        self.net = net
        self.clusters = clusters


def split_short_link(router, plan):
    """(short, long): `plan` split at its two nearest clusters.  `short` joins those two; `long` is the rest, with
    the two as one cluster (their pads, vias and pours), so it may end on either.  None, plan for two clusters."""
    cl = plan.clusters
    if len(cl) < 3:
        return None, plan
    aims = [cluster_aims(router, c) for c in cl]

    def gap(a, b):
        return min(max(abs(p[0] - q[0]), abs(p[1] - q[1])) for p in aims[a] for q in aims[b])
    a, b = min(((x, y) for x in range(len(cl)) for y in range(x + 1, len(cl))), key=lambda t: (gap(*t), t))
    merged = {"pads": cl[a]["pads"] + cl[b]["pads"], "vias": sorted(set(cl[a]["vias"]) | set(cl[b]["vias"])),
              "zones": cl[a]["zones"] + cl[b]["zones"]}
    rest = [c for k, c in enumerate(cl) if k not in (a, b)]
    return _SubPlan(plan.net, [cl[a], cl[b]]), _SubPlan(plan.net, [merged] + rest)


# the tries route_pair makes, in order: which line first, whether both lines' short links go in before either long
# run, the heuristic weight of the second line's search (x HEURISTIC_WEIGHT; 1 + PAIR_PENALTY: greedier, it reaches
# more often and follows less), the second line's via cost.  5R11 d42-dev on J1500 (0.5 mm-pitch single row, its
# ESD part under it on the back): no one of these met the rule on all four pairs; between them they do.
PAIR_TRIES = [(first, shorts, weight, via) for via in (6.0, 30.0) for shorts, weight in ((True, 1.0), (False, 2.0))
              for first in ("P", "N")]
PAIR_MIN_TRIES = 2             # tries made before stopping at the first that meets the rule (both orders compared)


def route_pair(router, plans, p_net, n_net, skew_max, extra=None, log=None):
    """Route a pair's two lines, the second beside the first (see above): PAIR_TRIES in turn, each checked against
    the pair rule after its short line is lengthened (when only the skew is over); stops at the first try that
    meets the rule once PAIR_MIN_TRIES are made, and keeps the best: fewest connections failed, fewest faults, more
    of the second line beside the first, least skew (ties: the earlier try).  Returns {"failed": {net: connections
    not made}, "first": net routed first, "try": index in PAIR_TRIES, "faults": [...], "lengthened": mm,
    "beside": share, "metrics": {net: (layers, vias, length)}}."""
    extra = extra or {}
    tries = []
    for index, (which, shorts, weight, second_via) in enumerate(PAIR_TRIES):
        if index >= PAIR_MIN_TRIES and any(t[0][:2] == (0, 0) for t in tries):
            break
        first, second = (p_net, n_net) if which == "P" else (n_net, p_net)
        router.rip([p_net, n_net])
        failed = {}
        long_ = {first: plans[first], second: plans[second]}
        if shorts:
            # each line's shortest link first (the connector's pin to its ESD part's pad, side by side), so that
            # neither line's long run walls in the other's pin (5R11 d42-dev: routed whole, the first line boxed in
            # the second's connector pin)
            for net in (first, second):
                short, long_[net] = split_short_link(router, plans[net])
                if short is not None:
                    res = route_net(router, short, via=PAIR_VIA_COST)
                    if res["failed"]:
                        failed[net] = failed.get(net, 0) + len(res["failed"])
        res = route_net(router, long_[first], via=PAIR_VIA_COST)
        if res["failed"]:
            failed[first] = failed.get(first, 0) + len(res["failed"])
        # the first line straightened before the second follows it; the second is not (a straighten would pull
        # it off the first)
        straighten(router, [first])
        mask = 0
        for k, _, _ in router.routed.get(first, {"segs": []})["segs"]:
            mask |= 1 << k
        for k in (extra.get(first) or ((), 0, 0))[0]:
            mask |= 1 << k
        # beside the first on its layers; failing that (the search's caps), plainly on its layers; then anywhere
        before = _copy(router.routed.get(second))
        for kw in ({"partner": first, "layers": mask or None, "windows": PAIR_WINDOWS,
                    "weight": HEURISTIC_WEIGHT * weight}, {"layers": mask or None}, {}):
            _restore(router, {second: before})
            res = route_net(router, long_[second], via=second_via, **kw)
            if not res["failed"]:
                break
        if res["failed"]:
            failed[second] = failed.get(second, 0) + len(res["failed"])
        beside = beside_share(router, second, first)
        lengthened = 0.0
        faults = pair_faults(router, p_net, n_net, skew_max, extra)
        if not failed and faults and all(f.startswith("skew") for f in faults):
            mp = line_metrics(router.routed.get(p_net), extra.get(p_net))
            mn = line_metrics(router.routed.get(n_net), extra.get(n_net))
            short_line, diff = (p_net, mn[2] - mp[2]) if mp[2] < mn[2] else (n_net, mp[2] - mn[2])
            # bring the skew to under a fifth of the limit: the bumps' length comes in whole grid steps
            lengthened = lengthen_line(router, short_line, diff - skew_max / 5)
            faults = pair_faults(router, p_net, n_net, skew_max, extra)
        mp = line_metrics(router.routed.get(p_net), extra.get(p_net))
        mn = line_metrics(router.routed.get(n_net), extra.get(n_net))
        key = (sum(failed.values()), len(faults), -round(beside, 2), round(abs(mp[2] - mn[2]), 3), index)
        tries.append((key, {"failed": failed, "first": first, "try": index, "faults": faults,
                            "lengthened": round(lengthened, 3), "beside": round(beside, 3)},
                      {n: _copy(router.routed.get(n)) for n in (p_net, n_net)}))
        if log:
            log(f"pair {p_net}: try {index} {PAIR_TRIES[index]}: failed {failed}, faults {faults}, "
                f"beside {beside:.2f}, lengthened {lengthened:.2f}")
    key, out, copper = min(tries, key=lambda t: t[0])
    _restore(router, copper)
    out["metrics"] = {n: line_metrics(router.routed.get(n), extra.get(n)) for n in (p_net, n_net)}
    return out


PAIR_STAGE_TRIES = 3            # pair orders route_pairs tries: as given, the pairs that missed the rule first, reversed


def route_pairs(router, plans, pairs, skew_max, extra=None, log=None):
    """Every pair of `pairs` [(P, N)] by route_pair, in up to PAIR_STAGE_TRIES orders (as given; the pairs that
    missed the rule first; reversed); keeps the best: fewest connections failed, then fewest pairs off the rule,
    then fewest faults.  Returns {(P, N): route_pair's result}, in the order of `pairs`."""
    nets = [n for pair in pairs for n in pair]
    orders = [list(pairs)]
    best = None
    k = 0
    while k < len(orders) and k < PAIR_STAGE_TRIES:
        order = orders[k]
        k += 1
        router.rip(nets)
        rows = {pr: route_pair(router, plans, pr[0], pr[1], skew_max, extra, log) for pr in order}
        key = (sum(sum(r["failed"].values()) for r in rows.values()), sum(1 for r in rows.values() if r["faults"]),
               sum(len(r["faults"]) for r in rows.values()))
        if log:
            log(f"pairs in order {[p for p, _ in order]}: failed {key[0]}, pairs off the rule {key[1]}")
        if best is None or key < best[0]:
            best = (key, rows, {n: _copy(router.routed.get(n)) for n in nets})
        if key == (0, 0, 0):
            break
        if k == 1:
            first = [pr for pr in pairs if rows[pr]["failed"] or rows[pr]["faults"]]
            for nxt in (first + [pr for pr in pairs if pr not in first], list(reversed(pairs))):
                if nxt not in orders:
                    orders.append(nxt)
    _, rows, copper = best
    _restore(router, copper)
    return {pr: rows[pr] for pr in pairs}


def write_copper(router, board, nets=None, locked=False, source=None):
    """Add the routed copper (of `nets`, default all) to the board as tracks and vias at class width.
    `source`: {net: copper} to write instead of router.routed (the frozen stages)."""
    source = router.routed if source is None else source
    for net in sorted(source if nets is None else nets):
        rec = source.get(net)
        if not rec:
            continue
        ni = board.GetNetsByName()[net]
        w = router.rule(net)[0]
        for k, a, b in rec["segs"]:
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(pcbnew.VECTOR2I(*[int(round(v * STEP * 1e6)) for v in a]))
            t.SetEnd(pcbnew.VECTOR2I(*[int(round(v * STEP * 1e6)) for v in b]))
            t.SetWidth(int(round(w * 1e6)))
            t.SetLayer(router.layer_ids[k])
            t.SetNet(ni)
            t.SetLocked(locked)
            board.Add(t)
        for i, j in rec["vias"]:
            v = pcbnew.PCB_VIA(board)
            v.SetPosition(pcbnew.VECTOR2I(int(round(i * STEP * 1e6)), int(round(j * STEP * 1e6))))
            v.SetWidth(int(round(router.via_d * 1e6)))
            v.SetDrill(int(round(router.via_drill * 1e6)))
            v.SetNet(ni)
            v.SetLocked(locked)
            board.Add(v)


# ---- conflicts, freezing, rip-up -------------------------------------------------------------------------------------

def _pt_seg(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0.0 if L == 0 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)


def _seg_seg(a, b, c, d):
    def orient(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    if orient(a, b, c) * orient(a, b, d) < 0 and orient(c, d, a) * orient(c, d, b) < 0:
        return 0.0
    return min(_pt_seg(*a, *c, *d), _pt_seg(*b, *c, *d), _pt_seg(*c, *a, *b), _pt_seg(*d, *a, *b))


def conflicts(router, net, segs, vias):
    """Other routed nets the copper (segs, vias) of `net` comes closer to than their clearance."""
    w, clr = router.rule(net)
    vr = router.via_d / 2
    mine = [(k, router.xy(*a), router.xy(*b), w / 2) for k, a, b in segs]
    mine += [(None, router.xy(*v), router.xy(*v), vr) for v in vias]
    near = set()
    for key in router._bucket_keys(segs, vias):
        near |= router.buckets.get(key, set())
    near.discard(net)
    out = set()
    for other in sorted(near):
        if other in out:
            continue
        ow, oc = router.rule(other)
        rec = router.routed[other]
        theirs = [(k, router.xy(*a), router.xy(*b), ow / 2) for k, a, b in rec["segs"]]
        theirs += [(None, router.xy(*v), router.xy(*v), vr) for v in rec["vias"]]
        gap = max(clr, oc) - 0.001
        hit = False
        for k1, a, b, r1 in mine:
            for k2, c, d, r2 in theirs:
                if k1 is not None and k2 is not None and k1 != k2:
                    continue
                if (max(a[0], b[0]) + r1 + r2 + gap < min(c[0], d[0]) or min(a[0], b[0]) - r1 - r2 - gap
                        > max(c[0], d[0]) or max(a[1], b[1]) + r1 + r2 + gap < min(c[1], d[1])
                        or min(a[1], b[1]) - r1 - r2 - gap > max(c[1], d[1])):
                    continue
                if _seg_seg(a, b, c, d) < r1 + r2 + gap:
                    hit = True
                    break
            if hit:
                break
        if hit:
            out.add(other)
    return out


def freeze(router, nets):
    """Move the routed copper of `nets` into the FIXED field: later stages route round it and never rip it."""
    frozen = router.__dict__.setdefault("frozen", {})
    for net in sorted(nets):
        rec = router.routed.get(net)
        if not rec:
            continue
        router.rip([net])
        frozen[net] = rec
        c, g = router.core, router.g
        w, nid, extra = router.rule(net)[0], router.net_id(net), router.extra(net)
        for k, a, b in rec["segs"]:
            (xa, ya), (xb, yb) = router.xy(*a), router.xy(*b)
            c.g_add_capsule(g, 0, 1 << k, xa, ya, xb, yb, w / 2, extra, nid, REACH)
        for i, j in rec["vias"]:
            x, y = router.xy(i, j)
            c.g_add_capsule(g, 0, (1 << len(ROUTE_LAYERS)) - 1, x, y, x, y, router.via_d / 2, extra, nid, REACH)
            c.g_novia_capsule(g, x, y, x, y, router.via_drill + router.hole_to_hole + VIA_MARGIN)


RIP_COST = 0.4                 # mm-equivalent per grid point crossed of another net's routed copper
RIP_RISE = 0.4                 # added to a net's own rip cost each time it is ripped
RIP_SETTLE = 6                 # a net ripped this often settles: no longer rippable (the queue must drain)
HIST_STEP = 50                 # um added to the history of each contested grid point per conflict
HIST_CAP = 400                 # um: history never makes a point cost more than 0.4 mm extra (the search stays focused)
HIST_WEIGHT = 0.001            # mm of cost per um of history
RIP_RETRY = ((60.0, 60_000_000),)   # a net that misses in rip-up gets one wide search (no history) before it fails


def ripup(router, plans, order, queue, max_reroutes, log=print):
    """Re-route the nets in `queue` allowing them through other nets' routed copper (at RIP_COST per point plus
    the history there); rip the nets they cross and queue those in turn (PathFinder-like, FIFO, deterministic).
    Contested points gather history, so a net that keeps losing goes round.  Stops when the queue is empty or after
    `max_reroutes`.  Returns {"reroutes", "left": nets still failing, "queue": nets not reached}."""
    rank = {n: k for k, n in enumerate(order)}
    queue = list(dict.fromkeys(queue))
    reroutes, left = 0, {}
    ripped = router.__dict__.setdefault("ripped", {})
    t_start = time.time()
    while queue and reroutes < max_reroutes:
        net = queue.pop(0)
        reroutes += 1
        router.rip([net])
        res = route_net(router, plans[net], rip=RIP_COST, hist=HIST_WEIGHT)
        if res["failed"]:
            router.rip([net])
            res = route_net(router, plans[net], rip=RIP_COST, windows=RIP_RETRY)
        rec = router.routed.get(net, {"segs": [], "vias": []})
        crossed = conflicts(router, net, rec["segs"], rec["vias"])
        if crossed:
            rt, _ = router.reqs(net)
            nid = router.net_id(net)
            for path in res["paths"]:
                for k, i, j in path:
                    if router.core.g_seen(router.g, 1, nid, k, i, j) < rt:
                        router.core.g_hist_add(router.g, k, i, j, HIST_STEP, HIST_CAP)
            router.rip(crossed)
            for n in sorted(crossed):
                ripped[n] = ripped.get(n, 0) + 1
                router.core.g_set_ripcost(router.g, router.net_id(n), RIP_COST + RIP_RISE * ripped[n]
                                          if ripped[n] < RIP_SETTLE else 1e4)
            for n in sorted(crossed, key=lambda n: rank.get(n, 1 << 30)):
                if n not in queue:
                    queue.append(n)
        if res["failed"]:
            left[net] = len(res["failed"])
        else:
            left.pop(net, None)
        if reroutes % 50 == 0:
            log(f"rip-up {reroutes}: queue {len(queue)}, failing {sum(left.values())}, "
                f"{time.time() - t_start:.0f} s")
    # nets still queued were ripped and not yet re-routed: route them cleanly where they fit
    for net in list(queue):
        res = route_net(router, plans[net])
        if res["failed"]:
            left[net] = len(res["failed"])
    return {"reroutes": reroutes, "left": left, "queue": queue}


# ---- straightening (anti-jag) ----------------------------------------------------------------------------------------
# After insanemembrane tools/build/straighten.py (the owner's A600 hand edits, 2026-11-23): cut each net's copper into
# chains between fixed points (pads, vias, T joints, junctions of 3 or more pieces); along a chain, replace the longest
# window that can become one straight run or a single 45-degree bend, close to the original (Hausdorff MAX_DEV) and
# clear of every other net (the clearance fields); of the two bend orders the one nearer the original wins, so a long
# 45-degree run is kept and extended.  Here every replacement must also keep the router's shape rules: 45-degree
# turns only, and at least MIN_RUN between two turns.

MAX_DEV = 0.6
DIR8 = {(1, 0): 0, (1, 1): 1, (0, 1): 2, (-1, 1): 3, (-1, 0): 4, (-1, -1): 5, (0, -1): 6, (1, -1): 7}


def _dir(a, b):
    di, dj = b[0] - a[0], b[1] - a[1]
    n = max(abs(di), abs(dj))
    if n == 0 or (di and dj and abs(di) != abs(dj)):
        return None
    return DIR8[(di // n, dj // n)]


def _len(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1]) * STEP


def shape_ok(pts, chamfer=None, min_run=None):
    """45-degree segments and turns; between two turns at least MIN_RUN, or, between two turns the same way (a
    mitred 90), at least `chamfer` mm when given (the compact mitre).  Ends are free."""
    dirs = []
    for a, b in zip(pts, pts[1:]):
        d = _dir(a, b)
        if d is None:
            return False
        dirs.append(d)
    turns = []
    for k in range(len(dirs) - 1):
        t = (dirs[k + 1] - dirs[k]) % 8
        if t in (2, 3, 4, 5, 6):
            return False
        turns.append(0 if t == 0 else (1 if t == 1 else -1))
    for k in range(1, len(dirs) - 1):
        if turns[k - 1] and turns[k]:
            need = chamfer if (chamfer is not None and turns[k - 1] == turns[k]) else (min_run or MIN_RUN)
            if _len(pts[k], pts[k + 1]) < need - 1e-9:
                return False
    return True


def _simplify(pts):
    out = [pts[0]]
    for p in pts[1:]:
        if p == out[-1]:
            continue
        if len(out) >= 2 and _dir(out[-2], out[-1]) == _dir(out[-1], p):
            out[-1] = p
        else:
            out.append(p)
    return out


def _samples(pts, step=2):
    out = []
    for a, b in zip(pts, pts[1:]):
        n = max(abs(b[0] - a[0]), abs(b[1] - a[1]))
        for m in range(0, n, step):
            out.append((a[0] + (b[0] - a[0]) * m / n, a[1] + (b[1] - a[1]) * m / n))
    out.append(pts[-1])
    return out


def _hausdorff(p, q):
    sp, sq = _samples(p), _samples(q)

    def one(a, b):
        return max(min(math.hypot(x - u, y - v) for u, v in b) for x, y in a)
    return max(one(sp, sq), one(sq, sp)) * STEP


def _octi(a, b):
    di, dj = b[0] - a[0], b[1] - a[1]
    if di == 0 or dj == 0 or abs(di) == abs(dj):
        return [[a, b]]
    m = min(abs(di), abs(dj))
    diag = (m if di > 0 else -m, m if dj > 0 else -m)
    orth = (di - diag[0], dj - diag[1])
    return [[a, (a[0] + orth[0], a[1] + orth[1]), b], [a, (a[0] + diag[0], a[1] + diag[1]), b]]


def net_chains(router, net, segs, vias):
    """Chains [(layer, [(i, j), ...], end pad cells or None)] of a net's routed segments, between fixed points.
    A chain with one end in a pad is turned so that end is last; its pad's grid points on the layer come with it."""
    pad_of = {}
    for k_pad, (_, n, _) in enumerate(router.pads):
        if n == net:
            for c in router.pad_cells(k_pad):
                pad_of.setdefault(c, k_pad)
    via_ij = set(vias) | {router.ij(x, y) for x, y in router.fixed_vias.get(net, [])}
    ends = {}
    for idx, (k, a, b) in enumerate(segs):
        ends.setdefault((k, a), []).append(idx)
        ends.setdefault((k, b), []).append(idx)
    on_line = set()
    for (k, p), lst in ends.items():
        for idx, (k2, a, b) in enumerate(segs):
            if k2 != k or idx in lst:
                continue
            d1, d2 = _dir(a, p), _dir(p, b)
            if d1 is not None and d1 == d2:
                on_line.add((k, p))
                break

    def fixed(k, p):
        return (len(ends[(k, p)]) != 2 or p in via_ij or (k, p[0], p[1]) in pad_of or (k, p) in on_line)

    def pad_end(k, p):
        """The pad's grid points on layer k if p is a chain end in a pad only (not a via or a joint)."""
        kp = pad_of.get((k, p[0], p[1]))
        if kp is None or p in via_ij or len(ends[(k, p)]) != 1 or (k, p) in on_line:
            return None
        return {(i, j) for kk, i, j in router.pad_cells(kp) if kk == k}
    used, chains = set(), []
    order = sorted(range(len(segs)), key=lambda x: segs[x])
    for start_idx in order:
        if start_idx in used:
            continue
        k, a, b = segs[start_idx]
        if not (fixed(k, a) or fixed(k, b)):
            continue
        p0 = a if fixed(k, a) else b
        pts, cur, idx = [p0], p0, start_idx
        while True:
            used.add(idx)
            _, s_, e = segs[idx]
            nxt = e if s_ == cur else s_
            pts.append(nxt)
            cur = nxt
            if fixed(k, cur):
                break
            cand = [x for x in ends[(k, cur)] if x not in used]
            if not cand:
                break
            idx = cand[0]
        last, first = pad_end(k, pts[-1]), pad_end(k, pts[0])
        if first is not None and last is None:
            pts, last = pts[::-1], first
        chains.append((k, pts, last))
    for idx in order:                      # loops without a fixed point: left alone
        if idx not in used:
            k, a, b = segs[idx]
            chains.append((k, [a, b], None))
            used.add(idx)
    return chains


def _ray_into(a, cells, reach=200):
    """For each of the 8 directions from `a`, the first grid point in `cells` along it (within `reach` steps)."""
    out = []
    for di, dj in DIR8:
        for m in range(1, reach):
            q = (a[0] + di * m, a[1] + dj * m)
            if q in cells:
                out.append(q)
                break
    return out


def _tee_points(segs):
    """(layer, (i, j)) of segment ends lying inside another segment of the net on the same layer (T joints)."""
    out = set()
    by_layer = {}
    for k, a, b in segs:
        by_layer.setdefault(k, []).append((a, b))
    for k, lst in by_layer.items():
        ends = {p for a, b in lst for p in (a, b)}
        for p in ends:
            for a, b in lst:
                if p in (a, b):
                    continue
                d1, d2 = _dir(a, p), _dir(p, b)
                if d1 is not None and d1 == d2:
                    out.add((k, p))
                    break
    return out


def _vias_inside(segs, vias):
    """(layer, via) for each via that stands inside a segment, not at its end.  It holds the other layer's copper, so
    the segment must not be moved off it (a carrier card, 1 January 2027: one net cut by 0.42 mm)."""
    out = set()
    for k, a, b in segs:
        for p in vias:
            p = tuple(p)
            d1, d2 = (None, None) if p in (tuple(a), tuple(b)) else (_dir(a, p), _dir(p, b))
            if d1 is not None and d1 == d2:
                out.add((k, p))
    return out


def _pieces(router, net, segs, vias):
    """How many separate pieces the net's pads, tracks and vias form, joints taken on grid points."""
    up = {}

    def top(x):
        while up.setdefault(x, x) != x:
            up[x] = up[up[x]]
            x = up[x]
        return x
    groups = [[(k, i, j) for k in range(8) for i, j in [v]] for v in vias]
    groups += [[tuple(c) for c in router.pad_cells(n)] for n, (_, m, _) in enumerate(router.pads) if m == net]
    for k, a, b in segs:
        n = max(abs(b[0] - a[0]), abs(b[1] - a[1]), 1)
        groups.append([(k, a[0] + (b[0] - a[0]) * m // n, a[1] + (b[1] - a[1]) * m // n) for m in range(n + 1)])
    for g in groups:
        for c in g[1:]:
            up[top(c)] = top(g[0])
    return len({top(g[0]) for g in groups if g})


def _window_cells(P, i, j):
    """Grid points strictly inside the polyline P[i..j]."""
    cells = set()
    for a, b in zip(P[i:j], P[i + 1:j + 1]):
        n = max(abs(b[0] - a[0]), abs(b[1] - a[1]))
        for m in range(n + 1):
            cells.add((a[0] + (b[0] - a[0]) * m // n, a[1] + (b[1] - a[1]) * m // n))
    cells.discard(P[i])
    cells.discard(P[j])
    return cells


def straighten_chain(router, net, k, pts, end_cells=None, tees=frozenset(), before=(), after=()):
    """`end_cells`: the grid points of the pad the chain's last point is in; the last window may then end on any
    of them (a straight run on into the pad instead of a bend at its edge).  `tees`: points where another branch
    joins this chain's copper (T joints); a window over one is never moved, or that branch would be cut off.
    `before`, `after`: a point of the fixed track that goes on at that end, so that the joint is a turn like any other."""
    rt, _ = router.reqs(net)
    nid = router.net_id(net)
    chamfer = router.rule(net)[0] + 0.01 if COMPACT_MITRE else None
    P = _simplify(pts)
    i, res = 0, [P[0]]
    while i < len(P) - 1:
        done = False
        for j in range(len(P) - 1, i + 1, -1):
            if tees and _window_cells(P, i, j) & tees:
                continue
            best = None
            cands = _octi(P[i], P[j])
            if j == len(P) - 1 and end_cells:
                cands += [[P[i], q] for q in _ray_into(P[i], end_cells) if q != P[j]]
            for path in cands:
                if len(path) >= j - i + 1:
                    continue
                if any(p == q for p, q in zip(path, path[1:])):
                    continue
                trial = _simplify(res[:-1] + path + P[j + 1:])
                if not shape_ok(_simplify([*before, *trial, *after]), chamfer, MIN_RUN_NETS.get(net, MIN_RUN)):
                    continue
                dev = _hausdorff(path, P[i:j + 1])
                if dev > MAX_DEV:
                    continue
                if not all(router.core.g_seg_free(router.g, nid, rt, *margins_um(), router.excess_um(net), k, a[0], a[1],
                                                  b[0], b[1]) == 1
                           for a, b in zip(path, path[1:])):
                    continue
                rank = (len(path), dev)
                if best is None or rank < best[0]:
                    best = (rank, path)
            if best:
                res += best[1][1:]
                i = j
                done = True
                break
        if not done:
            res.append(P[i + 1])
            i += 1
    return _simplify(res)


def straighten(router, nets=None):
    """Straighten every routed net (or `nets`); returns {net: (segments before, after)} for the nets changed."""
    changed = {}
    for net in sorted(router.routed if nets is None else nets):
        rec = router.routed.get(net)
        if not rec:
            continue
        new = []
        tees = _tee_points(rec["segs"]) | _vias_inside(rec["segs"], rec["vias"])
        pieces = _pieces(router, net, rec["segs"], rec["vias"])
        for k, pts, end_cells in net_chains(router, net, rec["segs"], rec["vias"]):
            layer_tees = {p for kk, p in tees if kk == k}
            behind = [[(p[0] - 40 * _STEPS[d][0], p[1] - 40 * _STEPS[d][1])] if d is not None else [] for p in (pts[0], pts[-1])
                      for d in [None if tuple(p) in {tuple(v) for v in rec["vias"]} else router.heads.get(net, {}).get((k, *p))]]
            out = straighten_chain(router, net, k, pts, end_cells, layer_tees, *behind) if len(pts) > 2 else pts
            new += [(k, min(a, b), max(a, b)) for a, b in zip(out, out[1:])]
        if sorted(new) != sorted((k, min(a, b), max(a, b)) for k, a, b in rec["segs"]):
            if _pieces(router, net, new, rec["vias"]) > pieces:      # a joint was lost: the net keeps its old copper
                continue
            changed[net] = (len(rec["segs"]), len(new))
            vias = list(rec["vias"])
            router.rip([net])
            router.add_routed(net, new, vias)
    return changed


def geometry_records(router, nets=None):
    """The routed copper as trackgeom track and via records (mm); an end is in a pad when it is one of the pad's
    grid points (where the router starts and ends tracks)."""
    in_pad = set()
    for k in range(len(router.pads)):
        if nets is None or router.pads[k][1] in nets:
            in_pad.update((router.pads[k][1],) + c for c in router.pad_cells(k))
    tracks, vias = [], []
    for net in sorted(router.routed if nets is None else nets):
        rec = router.routed.get(net)
        if not rec:
            continue
        w = router.rule(net)[0]
        for k, a, b in rec["segs"]:
            tracks.append({"start": list(router.xy(*a)), "end": list(router.xy(*b)), "width": w, "net": net,
                           "layer": ROUTE_LAYERS[k], "start_in_pad": (net, k) + tuple(a) in in_pad,
                           "end_in_pad": (net, k) + tuple(b) in in_pad})
        for i, j in rec["vias"]:
            vias.append({"pos": list(router.xy(i, j)), "net": net, "d": router.via_d})
        for x, y in router.fixed_vias.get(net, []):
            vias.append({"pos": [x, y], "net": net, "d": router.via_d})
    return tracks, vias


def load_copper(rec):
    """(segs, vias) from a JSON copy of a router.routed entry."""
    return ([(k, tuple(a), tuple(b)) for k, a, b in rec["segs"]], [tuple(v) for v in rec["vias"]])


# ---- negotiated congestion (PathFinder) --------------------------------------------------------------------------
# McMurchie and Ebeling's PathFinder, as the classic answer to the rip-up cycling ralice's LAYOUT_NOTES describe:
# while negotiating, routes may overlap other nets' routed copper (never fixed copper).  Each iteration re-routes
# every net in conflict, from scratch, with a present cost per grid point of others' copper that rises every
# iteration and a history cost on the points that stayed contested; nets give way where they have alternatives.
# Overlaps left after the last iteration are settled by priority: the later net in routing order is ripped and
# routed cleanly if it can be, else it is left unconnected.

PRES_START = 0.6               # mm per grid point through another net's copper, first iteration (0.2: d9, 475 nets piled up)
PRES_GROWTH = 1.5
PRES_MAX = 3.0
NEG_PLATEAU = 0                # > 0: stop negotiating after this many rounds in a row without a new low in nets in
NEG_PLATEAU_GAIN = 0.02        # conflict by at least this share (d36: rounds 13-24 gained little; 0: off)
PROGRESS_EVERY = 50           # nets between progress lines in long loops
NEG_HIST_STEP = 40             # um of history per contested grid point per iteration
NEG_ITERATIONS = 25
KEEP_COMPLETE = False          # a re-route in negotiation that joins fewer of a net's pads than its old copper did is
                               # undone (the old copper stays, conflicts and all, for the settling to resolve)
# Part 8 also tried negotiation memory after Freerouting (a detour-scaled rip cost, MazeRipupResolver; pairs of nets
# kept apart after repeated conflicts, RipupMemory) and the layer-direction cost (AGAINST_GRAIN 0.5).  Smoke tests
# (failing after 4 rounds, A band / A corridor; base 23 / 38): detour 32 / 33, memory 26 / 35, grain 76 / 35.  No
# gain in both areas, so that code is gone (docs/routing-report.md, part 6).


def _contested(router, net):
    """Grid points of `net`'s copper that overlap another net's routed copper (clearance included; the routed
    margins by segment direction, as the search)."""
    rt, rv = router.reqs(net)
    ea = router.excess_um(net)
    mo, md = (int(round(m * 1000)) for m in MARGIN_ROUTED)
    nid = router.net_id(net)
    rec = router.routed.get(net, {"segs": [], "vias": []})

    def short(c, need):         # the larger clearance of the two classes, as the search
        return (router.core.g_seen(router.g, 1, nid, *c) < need
                or (ea and router.core.g_seen(router.g, 3, nid, *c) < need + ea))
    out = []
    for k, a, b in rec["segs"]:
        need = rt + (md if a[0] != b[0] and a[1] != b[1] else mo)
        for c in router._seg_cells(k, a, b):
            if short(c, need):
                out.append(c)
    for i, j in rec["vias"]:
        for k in range(len(ROUTE_LAYERS)):
            if short((k, i, j), rv):
                out.append((k, i, j))
    return out


def plateaued(counts, rounds, gain):
    """True when none of the last `rounds` counts set a new low at least `gain` (a share) below the best before."""
    if len(counts) <= rounds:
        return False
    best = min(counts[:-rounds])
    return min(counts[-rounds:]) > best * (1 - gain)


def continue_rounds(state, iterations=None):
    """Rounds a resume of the saved negotiation `state` will run with `iterations` (default NEG_ITERATIONS),
    which counts from the saved run's first round: so a resume goes on exactly as the run would have.  Refused
    (SystemExit) when that is none: the saved run stopped on its own (plateau, or nothing left in conflict), or
    `iterations` is not above the rounds it already did."""
    iterations = NEG_ITERATIONS if iterations is None else iterations
    if state.get("stopped"):
        raise SystemExit(f"--continue-negotiation: the saved run stopped on its own after {state['it']} rounds "
                         f"(plateau, or no conflict left); resuming would run no round. Start a fresh run instead.")
    rounds = iterations - state["it"]
    if rounds <= 0:
        raise SystemExit(f"--continue-negotiation: the saved run already did {state['it']} rounds and "
                         f"NEG_ITERATIONS is {iterations}, which counts from its first round; set it above "
                         f"{state['it']} (for example {state['it'] + 11} for 11 more rounds).")
    return rounds


def negotiate(router, plans, order, start, iterations=None, log=print, start_failed=None, resume=None,
              checkpoint=None):
    """Route the nets in `start` (failed cleanly) by negotiated congestion; returns {"iterations", "left",
    "history": [(iteration, nets in conflict, connections failing)]}.  `start_failed`: {net: connections its
    copper leaves unmade} for the nets in `start` (KEEP_COMPLETE needs it; a start net without it is never kept).
    `iterations` counts rounds from the first, resumed or not.
    `checkpoint(state)` is called before the settling, with everything a later run needs to go on exactly as if it
    had never stopped ("it", "pres", "work", "failing", "unknown", "conflicted", "hist_rows"; the caller saves the
    copper and the history grid with it).  `resume=state` goes on from such a state: the router must already hold
    that copper and history.  Fresh, N rounds then resumed to M equals M rounds in one go (test_route_lastmile)."""
    rank = {n: k for k, n in enumerate(order)}
    iterations = NEG_ITERATIONS if iterations is None else iterations
    t0 = time.time()
    if resume:
        it0, pres = resume["it"], resume["pres"]
        work, unknown = list(resume["work"]), set(resume["unknown"])
        failing = dict(resume["failing"])
        hist_rows = [tuple(r) for r in resume["hist_rows"]]
        conflicted = set(resume["conflicted"])
    else:
        it0, pres = 0, PRES_START
        unknown = set(start) - set(start_failed or {})
        failing = {n: k for n, k in (start_failed or {}).items() if k}
        work = sorted(set(start), key=lambda n: rank.get(n, 1 << 30))
        hist_rows = []
        conflicted = set()
    next_it = it0
    stopped = bool(resume and resume.get("stopped"))
    for it in (range(it0, iterations) if not stopped else ()):
        for done_nets, net in enumerate(work, 1):
            if done_nets % PROGRESS_EVERY == 0:
                log(f"negotiate {it}: {done_nets} of {len(work)} re-routed, {time.time() - t0:.0f} s")
            old = router.routed.get(net)
            old = {"segs": list(old["segs"]), "vias": list(old["vias"])} if old else None
            old_failed = failing.get(net, 0)
            if net in unknown:
                old, old_failed = None, 0
                unknown.discard(net)
            router.rip([net])
            # a clean route first (it creates no conflict), except in the first iteration, where every net just
            # failed one
            res = route_net(router, plans[net], windows=CLEAN_TRY, reverse=False) if it else {"failed": [None]}
            if res["failed"]:
                router.rip([net])
                res = route_net(router, plans[net], rip=pres, hist=HIST_WEIGHT)
            if res["failed"]:
                router.rip([net])
                res = route_net(router, plans[net], rip=pres, windows=RIP_RETRY)
            if KEEP_COMPLETE and old is not None and len(res["failed"]) > old_failed:
                router.rip([net])
                router.add_routed(net, old["segs"], old["vias"])
                res = {"failed": [None] * old_failed}
            if res["failed"]:
                failing[net] = len(res["failed"])
            else:
                failing.pop(net, None)
        # who is in conflict now: the re-routed nets and every net they touch
        touched = set(work)
        for net in work:
            rec = router.routed.get(net)
            if rec:
                touched |= conflicts(router, net, rec["segs"], rec["vias"])
        conflicted = set()
        for net in sorted(touched):
            points = _contested(router, net)
            if points:
                conflicted.add(net)
                for c in points:
                    router.core.g_hist_add(router.g, *c, NEG_HIST_STEP, HIST_CAP)
        hist_rows.append((it, len(conflicted), sum(failing.values())))
        log(f"negotiate {it}: {len(work)} re-routed, {len(conflicted)} nets in conflict, "
            f"{sum(failing.values())} connections failing, pres {pres:.2f}, {time.time() - t0:.0f} s")
        pres_now = pres
        work = sorted(conflicted | set(failing), key=lambda n: rank.get(n, 1 << 30))
        pres = min(PRES_MAX, pres * PRES_GROWTH)
        next_it = it + 1
        if not conflicted and not failing:
            stopped = True
            break
        if NEG_PLATEAU and plateaued([row[1] for row in hist_rows], NEG_PLATEAU, NEG_PLATEAU_GAIN):
            log(f"negotiate: plateau after {len(hist_rows)} rounds, settling")
            pres, stopped = pres_now, True
            break
    if checkpoint is not None:
        checkpoint({"it": max(next_it, it0), "pres": pres, "work": work, "failing": dict(sorted(failing.items())),
                    "unknown": sorted(unknown), "conflicted": sorted(conflicted),
                    "hist_rows": [list(r) for r in hist_rows], "stopped": stopped})
    # settle what is still contested: the later net (routing order) gives way
    for net in sorted(conflicted, key=lambda n: -rank.get(n, 1 << 30)):
        if net not in router.routed or not _contested(router, net):
            continue
        router.rip([net])
        res = route_net(router, plans[net])
        if res["failed"]:
            failing[net] = len(res["failed"])
    return {"iterations": len(hist_rows), "left": failing, "history": hist_rows}


# ---- part 8: last-mile rip-up, via optimiser, parameters ---------------------------------------
# After Freerouting (freerouting-research.md, 2026-12-12): LastMileBlockerRipup / RetryNeighbourhood / BoardHistory
# (last_mile) and BatchOptimizer.optRouteItemOnBoard (optimise_vias).  Each is transactional where it changes routed copper (the old
# copper comes back unless the change is better) and deterministic (every order by routing rank, then name).

def _octile(a, b):
    di, dj = abs(a[0] - b[0]), abs(a[1] - b[1])
    return (max(di, dj) + (math.sqrt(2) - 1) * min(di, dj)) * STEP


def copper_length(rec):
    return sum(_octile(a, b) for _, a, b in rec["segs"])


def _copy(rec):
    return {"segs": list(rec["segs"]), "vias": list(rec["vias"])} if rec else None


def _restore(router, snapshot):
    """Put back the copper of every net in `snapshot` ({net: copy or None})."""
    router.rip(sorted(snapshot))
    for net in sorted(snapshot):
        if snapshot[net]:
            router.add_routed(net, snapshot[net]["segs"], snapshot[net]["vias"])


def nets_in_box(router, box):
    """Routed nets with copper (a segment or a via) inside the box (x0, y0, x1, y1) mm."""
    x0, y0, x1, y1 = box
    near = set()
    for bx in range(int(x0 // 4), int(x1 // 4) + 1):
        for by in range(int(y0 // 4), int(y1 // 4) + 1):
            near |= router.buckets.get((bx, by), set())
    out = set()
    for net in sorted(near):
        rec = router.routed.get(net)
        if not rec:
            continue
        if any(router._seg_near(seg, x0, y0, x1, y1) for seg in rec["segs"]) or any(
                x0 <= i * STEP <= x1 and y0 <= j * STEP <= y1 for i, j in rec["vias"]):
            out.add(net)
    return out


def failed_box(router, plan, failed):
    """mm box round the failed clusters and the nearest point of the rest of the net (the open airlines)."""
    joined = [ci for ci in range(len(plan.clusters)) if ci not in failed]
    pts = []
    for ci in failed:
        aims = cluster_aims(router, plan.clusters[ci])
        pts += aims
        others = [t for cj in joined for t in cluster_aims(router, plan.clusters[cj])]
        if others:
            pts.append(min(others, key=lambda t: (min(_octile(a, t) for a in aims), t)))
    xs = [p[0] * STEP for p in pts]
    ys = [p[1] * STEP for p in pts]
    return min(xs), min(ys), max(xs), max(ys)


LAST_MILE = 0                  # passes of last-mile rip-up over the nets still failing (0: off)
LAST_MILE_RIP = 3.0            # rip cost per grid point for the "crossed" try (PRES_MAX: as few crossings as can be)
LAST_MILE_BOXES = (1.0, 3.0)   # mm round the open airlines: the "box" tries, smallest first
LAST_MILE_VICTIMS = 16         # at most this many other nets ripped in one try
LAST_MILE_WINDOWS = WINDOWS + ((60.0, 20_000_000),)
LAST_MILE_TRIES = ("crossed", "box")   # which tries, in this order ("box" stands for every LAST_MILE_BOXES size,
                               # "group" for every LAST_MILE_GROUP_BOXES size; "reserve": the corridor's nets moved
                               # off it, to another layer or sideways, then the open net routed into the room)
LAST_MILE_CAP_SCALES = (1.0,)  # "crossed" tries at RIP_WINDOWS' caps times each of these, in turn: a long airline's
                               # search is cut off by the caps before it is blocked (lenice d41: x5 closed 3 of 4 nets)
LAST_MILE_TIERED = False       # True: each kind of try over every open net before the next kind (cheapest first)
LAST_MILE_DEPTH = 0            # > 0: a ripped net that fails cleanly pushes its blockers on, this many levels deep
LAST_MILE_GROUP_BOXES = (3.0, 10.0)    # "group" tries: every open net whose open box meets this one's (grown by r mm),
                               # with every net in the box ripped; the open nets go first, then the ripped ones


def _reroute(router, plans, nets, rank, snap=None, frozen=frozenset(), depth=0):
    """Route `nets` (already ripped) cleanly in routing order; {net: connections failing}.  With LAST_MILE_DEPTH
    above `depth` (and `snap`, the try's snapshot), a net that fails cleanly is routed through the others' copper
    instead, the nets it crosses are ripped (their copper first saved in `snap`) and routed again the same way, one
    level deeper: the blockers are pushed along a chain (task 5R11)."""
    out = {}
    for net in sorted(nets, key=lambda n: (rank.get(n, 1 << 30), n)):
        res = route_net(router, plans[net], windows=LAST_MILE_WINDOWS)
        if res["failed"] and snap is not None and depth < LAST_MILE_DEPTH:
            router.rip([net])
            res2 = route_net(router, plans[net], rip=LAST_MILE_RIP, windows=RIP_WINDOWS)
            rec = router.routed.get(net, {"segs": [], "vias": []})
            more = conflicts(router, net, rec["segs"], rec["vias"]) - set(frozen) - {net}
            if len(res2["failed"]) < len(res["failed"]) and more and len(snap) + len(more) <= 2 * LAST_MILE_VICTIMS:
                for v in sorted(more):
                    snap.setdefault(v, _copy(router.routed.get(v)))
                router.rip(sorted(more))
                res = res2
                out.update(_reroute(router, plans, more, rank, snap, frozen, depth + 1))
            else:
                router.rip([net])
                res = route_net(router, plans[net], windows=LAST_MILE_WINDOWS)
        if res["failed"]:
            out[net] = len(res["failed"])
    return out


def last_mile(router, plans, order, left, frozen=(), log=print, on_gain=None):
    """Last-mile rip-up for the nets still failing (`left`: {net: connections failing}).  For each, in routing
    order, the tries are:
    - "crossed": route it through other nets' copper at LAST_MILE_RIP per point; rip the nets it crosses; route
      those again cleanly;
    - "box" r: rip every other net with copper within r mm of its open airlines; route it cleanly first, then them.
    A try is kept only if the failing connections of the nets it touched fall; otherwise their copper is put back
    exactly.  Frozen nets are never ripped.  Repeats while a pass gains (at most LAST_MILE passes).
    `on_gain(left)`, when given, is called after every kept try with the nets still failing (a checkpoint).
    Returns {"left": {net: failing}, "rows": [(net, try, victims, before, after, kept)]}."""
    rank = {n: k for k, n in enumerate(order)}
    left = {n: v for n, v in left.items() if v}
    frozen = set(frozen)
    rows = []
    t0 = time.time()
    for _ in range(LAST_MILE):
        gained = False
        open_boxes = {}
        if "group" in LAST_MILE_TRIES and LAST_MILE_GROUP_BOXES:
            for n in sorted(left):
                if n in plans and n not in frozen:
                    b = _open_box(router, plans, n)
                    if b is not None:
                        open_boxes[n] = b
        kinds = ([f"crossed x{c:g}" if c != 1 else "crossed" for c in LAST_MILE_CAP_SCALES]
                 if "crossed" in LAST_MILE_TRIES else []) + (
            [f"box {r:g}" for r in LAST_MILE_BOXES] if "box" in LAST_MILE_TRIES else []) + (
            [f"group {r:g}" for r in LAST_MILE_GROUP_BOXES] if "group" in LAST_MILE_TRIES else []) + (
            ["reserve"] if "reserve" in LAST_MILE_TRIES else [])
        nets = sorted(left, key=lambda n: (rank.get(n, 1 << 30), n))
        # each net's tries in turn, or (LAST_MILE_TIERED) each kind of try over every open net before the next,
        # dearer kind: the cheap tries close what they can first (lenice d42: one net's box tries took 3 h each)
        pairs = ([(net, kind) for kind in kinds for net in nets] if LAST_MILE_TIERED
                 else [(net, kind) for net in nets for kind in kinds])
        closed = set()
        for net, kind in pairs:
            if (net in closed or net not in left or net in frozen or net not in plans
                    or (CLOSE_ONLY and net not in CLOSE_ONLY)):
                continue
            if True:
                before_left = dict(left)
                snap = {net: _copy(router.routed.get(net))}
                router.rip([net])
                if kind.startswith("crossed"):
                    scale = float(kind.split("x")[1]) if " x" in kind else 1.0
                    windows = tuple((w, int(cap * scale)) for w, cap in RIP_WINDOWS)
                    res = route_net(router, plans[net], rip=LAST_MILE_RIP, windows=windows)
                    rec = router.routed.get(net, {"segs": [], "vias": []})
                    victims = conflicts(router, net, rec["segs"], rec["vias"]) - frozen - {net}
                    if len(res["failed"]) >= left[net] or len(victims) > LAST_MILE_VICTIMS:
                        _restore(router, snap)
                        rows.append((net, kind, len(victims), left[net], None, False))
                        continue
                    for v in sorted(victims):
                        snap[v] = _copy(router.routed.get(v))
                    router.rip(sorted(victims))
                    after = {net: len(res["failed"])} if res["failed"] else {}
                    after.update(_reroute(router, plans, victims, rank, snap, frozen))
                elif kind == "reserve":
                    # reserve the open net's corridor (its cheapest route with others' copper almost free): the
                    # nets on it are routed again with a cost on the corridor, so they move off it, to another layer
                    # or sideways, and then the open net is routed cleanly into the room (task 5R11)
                    res = route_net(router, plans[net], rip=DIAG_RIP, windows=LAST_MILE_WINDOWS)
                    rec = router.routed.get(net, {"segs": [], "vias": []})
                    victims = conflicts(router, net, rec["segs"], rec["vias"]) - frozen - {net}
                    if len(res["failed"]) >= left[net] or not victims or len(victims) > LAST_MILE_VICTIMS:
                        _restore(router, snap)
                        rows.append((net, kind, len(victims), left[net], None, False))
                        continue
                    lane = _corridor_cells(router, net, rec)
                    for v in sorted(victims):
                        snap[v] = _copy(router.routed.get(v))
                    router.rip(sorted(victims | {net}))
                    hist = router.history_bytes()
                    for k, i, j in lane:
                        router.core.g_hist_add(router.g, k, i, j, RESERVE_UM, 65000)
                    after = {}
                    for v in sorted(victims, key=lambda n: (rank.get(n, 1 << 30), n)):
                        # from the second window up: a small window finds the way along the corridor (dear, but
                        # found) and stops there, never seeing the way round it
                        r2 = route_net(router, plans[v], hist=RESERVE_WEIGHT,
                                       windows=LAST_MILE_WINDOWS[1:] or LAST_MILE_WINDOWS)
                        if r2["failed"]:
                            after[v] = len(r2["failed"])
                    router.set_history(hist)
                    r1 = route_net(router, plans[net], windows=LAST_MILE_WINDOWS)
                    if r1["failed"]:
                        after[net] = len(r1["failed"])
                    retry = sorted(n for n in after if n != net)
                    if retry:                      # a victim that found no way off the corridor: plainly, last
                        router.rip(retry)
                        for v in retry:
                            r2 = route_net(router, plans[v], windows=LAST_MILE_WINDOWS)
                            if r2["failed"]:
                                after[v] = len(r2["failed"])
                            else:
                                after.pop(v)
                elif kind.startswith("group"):
                    res = route_net(router, plans[net], windows=LAST_MILE_WINDOWS)
                    if not res["failed"]:
                        victims, after = set(), {}
                    else:
                        r = float(kind.split()[1])
                        x0, y0, x1, y1 = failed_box(router, plans[net], res["failed"])
                        box = (x0 - r, y0 - r, x1 + r, y1 + r)
                        _restore(router, snap)
                        group = {n for n in left if n != net and n not in frozen and n in plans and n in open_boxes
                                 and _boxes_meet(box, open_boxes[n])}
                        victims = (nets_in_box(router, box) | group) - frozen - {net}
                        if len(victims) > LAST_MILE_VICTIMS or not victims:
                            rows.append((net, kind, len(victims), left[net], None, False))
                            continue
                        for v in sorted(victims):
                            snap[v] = _copy(router.routed.get(v))
                        router.rip(sorted(victims | {net}))
                        first = sorted(group | {net}, key=lambda n: (rank.get(n, 1 << 30), n))
                        after = _reroute(router, plans, first, rank, snap, frozen)
                        after.update(_reroute(router, plans, victims - group, rank, snap, frozen))
                else:
                    res = route_net(router, plans[net], windows=LAST_MILE_WINDOWS)
                    if not res["failed"]:
                        victims, after = set(), {}
                    else:
                        r = float(kind.split()[1])
                        x0, y0, x1, y1 = failed_box(router, plans[net], res["failed"])
                        victims = nets_in_box(router, (x0 - r, y0 - r, x1 + r, y1 + r)) - frozen - {net}
                        if len(victims) > LAST_MILE_VICTIMS or not victims:
                            _restore(router, snap)
                            rows.append((net, kind, len(victims), left[net], None, False))
                            continue
                        for v in sorted(victims):
                            snap[v] = _copy(router.routed.get(v))
                        router.rip(sorted(victims | {net}))
                        after = _reroute(router, plans, [net], rank, snap, frozen)
                        after.update(_reroute(router, plans, victims, rank, snap, frozen))
                touched = sorted(snap)
                was = sum(before_left.get(n, 0) for n in touched)
                now = sum(after.get(n, 0) for n in touched)
                keep = now < was
                rows.append((net, kind, len(victims), was, now, keep))
                log(f"last-mile {net} {kind}: {len(victims)} ripped, failing {was} -> {now}, "
                    f"{'kept' if keep else 'undone'}, {time.time() - t0:.0f} s")
                if keep:
                    for n in touched:
                        left.pop(n, None)
                    left.update(after)
                    gained = True
                    closed.add(net)
                    if on_gain is not None:
                        on_gain(dict(left))
                    continue
                _restore(router, snap)
        log(f"last-mile: {sum(left.values())} connections failing on {len(left)} nets, "
            f"{sum(1 for r in rows if r[5])} tries kept of {len(rows)}, {time.time() - t0:.0f} s")
        if not gained:
            break
    return {"left": left, "rows": rows}


DRIFT_WINDOWS = ((3.0, 60_000), (12.0, 250_000), (60.0, 800_000))   # a failing search is dear: small caps
DRIFT_COSTS = (0.2, 0.5, 1.0, 2.0, 4.0)      # price of a point through another net's copper, drawn anew for each try


def drift(router, plans, left, seed=0, stop=None, on_gain=None, worse=0.0, spread=10 ** 6, victims_max=12, log=print):
    """Close the open nets `left` ({net: connections failing}) by rip-up tries that may also go sideways: a try is
    kept when no more connections fail than before (last_mile wants fewer), so an open connection wanders to where
    there is room for it.  Every try draws an open net, a price for others' copper, a way (through the copper, or
    everything near the gap taken out) and the order in which the others go back.  worse: the chance of keeping a
    try that costs one connection more, as long as no more than `spread` over the best are open: with one or two left,
    ties alone run into a dead end.  Deterministic for a given seed; stop() ends it.
    Puts back the best state seen and returns its {net: failing}."""
    import random
    rnd = random.Random(seed)
    left = {n: v for n, v in left.items() if v}
    total = best = sum(left.values())
    kept, best_left = {n: _copy(router.routed.get(n)) for n in plans}, dict(left)
    heat, tries, moves = {}, 0, 0
    while left and not (stop and stop()):
        tries += 1
        net = rnd.choice(sorted(left))
        snap = {net: _copy(router.routed.get(net))}
        router.rip([net])
        near = rnd.random() < 0.3
        if near:
            res = route_net(router, plans[net], windows=DRIFT_WINDOWS)
            victims = set()
            if res["failed"]:
                r = rnd.choice((0.2, 0.5, 1.0, 2.0))
                x0, y0, x1, y1 = failed_box(router, plans[net], res["failed"])
                victims = nets_in_box(router, (x0 - r, y0 - r, x1 + r, y1 + r)) - {net}
                if not victims or len(victims) > victims_max:
                    _restore(router, snap)
                    continue
        else:
            for n in plans:          # a net often taken out in vain gets dearer for this try
                router.core.g_set_ripcost(router.g, router.net_id(n), 0)
            cost = rnd.choice(DRIFT_COSTS)
            for n in rnd.sample(sorted(plans), len(plans) // 4):
                router.core.g_set_ripcost(router.g, router.net_id(n), cost * rnd.choice((2, 4)))
            res = route_net(router, plans[net], rip=cost)
            rec = router.routed.get(net, {"segs": [], "vias": []})
            victims = conflicts(router, net, rec["segs"], rec["vias"]) - {net}
            if len(res["failed"]) > left[net] or len(victims) > victims_max:
                _restore(router, snap)
                continue
        for v in sorted(victims):
            snap[v] = _copy(router.routed.get(v))
        was = sum(left.get(n, 0) for n in snap)
        order = sorted(victims)
        rnd.shuffle(order)
        if near and victims:
            router.rip(sorted(victims | {net}))
            order.insert(0, net)
            after = {}
        else:
            router.rip(sorted(victims))
            after = {net: len(res["failed"])} if res["failed"] else {}
        limit = was + (1 if rnd.random() < worse and total < best + spread else 0)
        for v in order:
            res = route_net(router, plans[v], windows=DRIFT_WINDOWS)
            if res["failed"]:
                after[v] = len(res["failed"])
                if sum(after.values()) > limit:
                    break
        now = sum(after.values())
        if now > limit:
            _restore(router, snap)
            continue
        moves += 1
        for n in snap:
            left.pop(n, None)
        left.update(after)
        total += now - was
        if total < best:
            best, best_left = total, dict(left)
            kept = {n: _copy(router.routed.get(n)) for n in plans}
            if on_gain is not None:
                on_gain(dict(left))
    for n in plans:
        router.core.g_set_ripcost(router.g, router.net_id(n), 0)
    _restore(router, kept)
    log(f"drift: {tries} tries, {moves} kept, best {best}")
    return best_left


# ---- closing the last connections (task 5R11, owner 2026-12-18: the router itself closes the board) --------------
# Escalating last-mile (see last_mile: LAST_MILE_DEPTH blocker chains, "group" tries) is the method.  Regional
# negotiation was tried and dropped: on lenice d41 it went from 48 open to 150 and 141 (pcb-routing lessons).

DIAG_ESCAPE_MM = 2.0           # diagnose_open: a pad end "escapes" when a path leaves this far from it
DIAG_RIP = 0.01                # diagnose_open: the corridor search's cost per point of other nets' routed copper


RESERVE_UM = 400               # "reserve" tries: history (um) put on the open net's corridor while the nets on it...
RESERVE_WEIGHT = 0.005         # ...are routed again at this history weight (mm per um): 2 mm a corridor point
RESERVE_REACH = 0.3            # mm round the corridor's copper that is reserved (about a track and its clearance)


def _corridor_cells(router, net, rec):
    """{(layer, i, j)} within RESERVE_REACH of `rec`'s copper: its segments on their layer, its vias on every layer."""
    r = int(math.ceil(RESERVE_REACH / STEP))
    disc = [(di, dj) for di in range(-r, r + 1) for dj in range(-r, r + 1) if di * di + dj * dj <= r * r]
    out = set()
    pts = []
    for k, a, b in rec["segs"]:
        pts += [(k, i, j) for k, i, j in router._seg_cells(k, a, b)]
    for i, j in rec["vias"]:
        pts += [(k, i, j) for k in range(len(ROUTE_LAYERS))]
    for k, i, j in pts:
        for di, dj in disc:
            if 0 <= i + di < router.nx and 0 <= j + dj < router.ny:
                out.add((k, i + di, j + dj))
    return sorted(out)


def _escape(router, net, cells, centre, reach, rip):
    """True if a track of `net` can get from `cells` to the edge of the box `reach` mm round `centre` (grid point),
    on any routing layer (other nets' routed copper passable at `rip` per point when rip > 0)."""
    m = int(round(reach / STEP))
    ci, cj = centre
    ring = []
    for d in range(-m, m + 1, 2):
        for i, j in ((ci + d, cj - m), (ci + d, cj + m), (ci - m, cj + d), (ci + m, cj + d)):
            if 0 <= i < router.nx and 0 <= j < router.ny:
                ring.append((i, j))
    ring = sorted(set(ring))
    goals = [(k, i, j) for i, j in ring for k in range(len(ROUTE_LAYERS))]
    aims = ring[::4] or ring
    n, _, path = router.search(net, cells, goals, aims, [centre] + aims[:1], reach + 0.5, 400_000, rip=rip)
    return path is not None


def diagnose_open(router, plans, net):
    """Why `net` has open connections (task 5R11): for each open airline (cluster not joined by a clean route), at
    its two ends, whether a track can escape DIAG_ESCAPE_MM from the pad (with the routed copper; and, if not, with
    other nets' routed copper ignored: a block by fixed copper (pads, fan-out, frozen nets) is a placement matter); then the
    corridor: the cheapest route with other nets' routed copper nearly free (DIAG_RIP), its length, layers, vias and
    the nets and layers whose copper lies on it.  The router's copper is left as it was.  Returns a dict:
    {"net", "open", "ends": [{"xy", "escape", "escape_ignoring_routed"}], "corridor": {"found", "length", "layers",
    "vias", "blockers": {net: [layer names]}}, "class": "pin-escape" | "pin-escape (fixed)" | "corridor" |
    "corridor (fixed)" | "routes clean"}."""
    plan = plans[net]
    snap = {net: _copy(router.routed.get(net))}
    router.rip([net])
    res = route_net(router, plan, windows=LAST_MILE_WINDOWS)
    if not res["failed"]:
        _restore(router, snap)
        return {"net": net, "open": 0, "ends": [], "corridor": {}, "class": "routes clean"}
    failed = res["failed"]
    joined = [ci for ci in range(len(plan.clusters)) if ci not in failed]
    ends = []
    for ci in failed:
        aims = cluster_aims(router, plan.clusters[ci])
        cells = cluster_cells(router, plan.clusters[ci])
        others = [t for cj in joined for t in cluster_aims(router, plan.clusters[cj])]
        near = min(others, key=lambda t: (min(_octile(a, t) for a in aims), t)) if others else None
        for xy, cs in ((aims[0], cells), (near, None)):
            if xy is None:
                continue
            if cs is None:            # the joined side's end: the cells of the cluster holding that point
                cj = next(c for c in joined if xy in cluster_aims(router, plan.clusters[c]))
                cs = cluster_cells(router, plan.clusters[cj])
            ok = _escape(router, net, cs, xy, DIAG_ESCAPE_MM, 0.0)
            ok_fixed = ok or _escape(router, net, cs, xy, DIAG_ESCAPE_MM, DIAG_RIP)
            ends.append({"xy": [round(xy[0] * STEP, 2), round(xy[1] * STEP, 2)], "escape": ok,
                         "escape_ignoring_routed": ok_fixed})
    # the corridor: other nets' routed copper nearly free
    router.rip([net])
    res2 = route_net(router, plan, rip=DIAG_RIP, windows=LAST_MILE_WINDOWS)
    rec = router.routed.get(net, {"segs": [], "vias": []})
    blockers = {}
    for k, a, b in rec["segs"]:
        for other in sorted(conflicts(router, net, [(k, a, b)], [])):
            blockers.setdefault(other, set()).add(ROUTE_LAYERS[k])
    for v in rec["vias"]:
        for other in sorted(conflicts(router, net, [], [v])):
            blockers.setdefault(other, set()).add("via")
    corridor = {"found": len(res2["failed"]) < len(failed), "open_ignoring_routed": len(res2["failed"]),
                "length": round(copper_length(rec), 2), "layers": sorted({ROUTE_LAYERS[k] for k, _, _ in rec["segs"]}),
                "vias": len(rec["vias"]),
                "blockers": {n: sorted(v) for n, v in sorted(blockers.items())}}
    _restore(router, snap)
    if any(not e["escape_ignoring_routed"] for e in ends):
        kind = "pin-escape (fixed)"
    elif any(not e["escape"] for e in ends):
        kind = "pin-escape"
    elif res2["failed"]:
        kind = "corridor (fixed)"
    else:
        kind = "corridor"
    return {"net": net, "open": len(failed), "ends": ends, "corridor": corridor, "class": kind}


CLOSE_ONLY = ()                # nets last_mile tries (a development aid: () means every open net)


def _boxes_meet(a, b):
    return a[0] <= b[2] and b[0] <= a[2] and a[1] <= b[3] and b[1] <= a[3]


def _open_box(router, plans, net):
    """mm box round `net`'s open airlines (failed_box), found by routing it again cleanly; its copper comes back.
    None if that clean route joins every cluster (the copper is then left as routed)."""
    snap = {net: _copy(router.routed.get(net))}
    router.rip([net])
    res = route_net(router, plans[net], windows=LAST_MILE_WINDOWS)
    if not res["failed"]:
        return None
    box = failed_box(router, plans[net], res["failed"])
    _restore(router, snap)
    return box


VIA_OPT_COST = 0.0             # > 0: per-net via optimiser at this via cost (mm-equivalent); 0: off
VIA_OPT_LONGER = 1.1           # a re-route may be at most this much longer (plus VIA_OPT_SLACK mm) than the old one
VIA_OPT_SLACK = 2.0
VIA_OPT_LOG_EVERY = 25         # a progress line every this many nets


def optimise_vias(router, plans, order, left, frozen=(), log=print):
    """For each complete net with vias, in routing order: rip it and route it again cleanly at VIA_OPT_COST per
    via; keep the new copper only if every connection is made, it has fewer vias, and it is at most
    VIA_OPT_LONGER x + VIA_OPT_SLACK as long; otherwise put the old copper back.  Returns
    {"nets": tried, "kept": kept, "vias_before", "vias_after"}."""
    global VIA_COST
    rank = {n: k for k, n in enumerate(order)}
    frozen = set(frozen)
    before = sum(len(r["vias"]) for r in router.routed.values())
    tried = kept = 0
    t0 = time.time()
    saved = VIA_COST
    try:
        for net in sorted(router.routed, key=lambda n: (rank.get(n, 1 << 30), n)):
            rec = router.routed.get(net)
            if net in frozen or net in left or net not in plans or not rec or not rec["vias"]:
                continue
            tried += 1
            snap = {net: _copy(rec)}
            router.rip([net])
            VIA_COST = VIA_OPT_COST
            res = route_net(router, plans[net])
            VIA_COST = saved
            new = router.routed.get(net, {"segs": [], "vias": []})
            if (not res["failed"] and len(new["vias"]) < len(snap[net]["vias"])
                    and copper_length(new) <= copper_length(snap[net]) * VIA_OPT_LONGER + VIA_OPT_SLACK):
                kept += 1
            else:
                _restore(router, snap)
            if tried % VIA_OPT_LOG_EVERY == 0:
                vias = sum(len(r["vias"]) for r in router.routed.values())
                log(f"via optimiser: {tried} nets tried, {kept} kept, vias {before} -> {vias}, "
                    f"{time.time() - t0:.0f} s")
    finally:
        VIA_COST = saved
    after = sum(len(r["vias"]) for r in router.routed.values())
    log(f"via optimiser: {kept} of {tried} nets re-routed, vias {before} -> {after}, {time.time() - t0:.0f} s")
    return {"nets": tried, "kept": kept, "vias_before": before, "vias_after": after}


# Settings --params may change (route.py, route_area.py): the costs and limits of the search, negotiation and the
# part 8 steps.  Structural constants (STEP, the layers, the paths, the net codes) are not settings.
TUNABLES = ("BEND_COST", "VIA_COST", "HEURISTIC_WEIGHT", "AGAINST_GRAIN", "WINDOWS", "RIP_WINDOWS",
            "RIP_HEURISTIC_WEIGHT", "CLEAN_TRY", "RIP_RETRY", "HIST_CAP", "HIST_WEIGHT", "PRES_START", "PRES_GROWTH",
            "PRES_MAX", "NEG_HIST_STEP", "NEG_ITERATIONS", "KEEP_COMPLETE", "NEG_PLATEAU", "NEG_PLATEAU_GAIN",
            "PROGRESS_EVERY", "LAST_MILE", "LAST_MILE_RIP", "LAST_MILE_BOXES", "LAST_MILE_VICTIMS",
            "LAST_MILE_WINDOWS", "LAST_MILE_TRIES", "VIA_OPT_COST", "VIA_OPT_LONGER", "VIA_OPT_SLACK",
            "VIA_OPT_LOG_EVERY", "LAST_MILE_DEPTH", "LAST_MILE_GROUP_BOXES", "LAST_MILE_CAP_SCALES", "LAST_MILE_TIERED", "CLOSE_ONLY")


def _typed(name, value, default):
    """`value` in the type of `default` (int may stand for float; a list for a tuple, element by element)."""
    if isinstance(default, bool):
        ok = isinstance(value, bool)
    elif isinstance(default, float):
        ok = isinstance(value, (int, float)) and not isinstance(value, bool)
        value = float(value) if ok else value
    elif isinstance(default, int):
        ok = isinstance(value, int) and not isinstance(value, bool)
    elif isinstance(default, tuple):
        ok = isinstance(value, (list, tuple)) and (not default or len(value) > 0)
        if ok and default:            # position by position when the lengths agree, else like the first element
            value = tuple(_typed(name, v, default[k] if len(value) == len(default) else default[0])
                          for k, v in enumerate(value))
    else:
        ok = type(value) is type(default)
    if not ok:
        raise SystemExit(f"--params: {name} must be like {default!r}, not {value!r}")
    return value


def apply_params(params):
    """Set this module's settings (TUNABLES) from a dict (a --params JSON file), each checked against its
    default's type (an int may stand for a float, a list for a tuple), all before anything is routed: a typo or a
    quoted number is refused at once, not hours later.  Keys starting with "_" are comments.  Returns the
    settings applied."""
    applied = {}
    for name, value in sorted(params.items()):
        if name.startswith("_"):
            continue
        if name not in TUNABLES:
            raise SystemExit(f"--params: {name!r} is not a grid_route setting (see TUNABLES)")
        applied[name] = _typed(name, value, globals()[name])
    for name, value in applied.items():
        globals()[name] = value
    return applied


def settings():
    """Every setting's current value, for the provenance of a run."""
    return {name: globals()[name] for name in TUNABLES}
