# Reference copy from ~/Devel/ralice/tools/kigen/trackclean.py at 08f044e (copied 2026-12-13). Project-bound: adapt it, it does not run from here.
"""Scripted post-route track cleanup (runs under KiCad's Python, pcbnew).

KiCad 10's Python API does not expose TRACKS_CLEANER (checked:
``dir(pcbnew)`` has no cleaner class and BOARD has no cleanup method), so
this module does the cleanup itself. It works on the chains defined by
``trackgeom`` (same node clustering and terminal rules as the tests):

1. micro segments (< 10 um): deleted. When they join two segments at a
   free node, the corner is moved to the intersection of the neighbours'
   lines (directions unchanged), or a parallel offset is handled as a jog.
2. collinear neighbours at a free node: merged into one segment.
3. +45/-45 jogs (middle < 0.5 mm): straightened by moving one outer
   segment sideways onto the other's line. The far corner of the moved
   segment slides along its neighbour's line (all directions unchanged),
   or, if that end is in a pad / on a via, the end moves within the same
   pad / via. Only if every variant would violate clearance is the jog
   kept and recorded as blocked.
   Hairpins (+-135/-+135 round a middle shorter than the track width,
   which trackgeom counts as kinks) are straightened the same way (A/B).
4. composite acute bends (two turns of 90 + 45 deg within a track width):
   the middle segment is lengthened so the two turns become separate bends.

Every change is checked against the copper of other nets on the layer
(tracks, vias, pads, NPTH holes), track keepout rule areas and the board
edge before it is applied. ``cleanup`` returns statistics and the list of
blocked jogs; ``board.route`` re-runs kicad-cli DRC afterwards and refuses
the result if it got worse.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

import pcbnew

from . import trackgeom

NM = 1e6
CLEARANCE = 0.2 + 0.005          # netclass clearance (Default and Power)
EDGE_CLEARANCE = 0.3 + 0.005
HOLE_CLEARANCE = 0.25 + 0.005
MIN_SEG = 0.02                   # never leave a segment shorter than this


def _nm(p) -> "pcbnew.VECTOR2I":
    return pcbnew.VECTOR2I(int(round(p[0] * NM)), int(round(p[1] * NM)))


def _mm(v) -> Tuple[float, float]:
    return (v.x / NM, v.y / NM)


def _unit(v):
    L = math.hypot(*v)
    return (v[0] / L, v[1] / L)


def _cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _intersect(p, d, q, e) -> Optional[Tuple[float, float]]:
    """Intersection of lines p + s*d and q + t*e (None if parallel)."""
    den = _cross(d, e)
    if abs(den) < 1e-9:
        return None
    s = _cross((q[0] - p[0], q[1] - p[1]), e) / den
    if abs(s) > 1000.0:                 # nearly parallel: no usable corner
        return None
    return (p[0] + s * d[0], p[1] + s * d[1])


class Obstacles:
    """Other-net copper, keepouts and the edge, bucketed on a 2 mm grid."""

    CELL = 2.0

    def __init__(self, board):
        self.board = board
        self.grid: Dict[tuple, list] = {}
        for t in board.GetTracks():
            layers = ([t.GetLayer()] if t.GetClass() == "PCB_TRACK"
                      else list(t.GetLayerSet().CuStack()))
            for l in layers:
                self._add(t.GetBoundingBox(), l, t.GetNetname(),
                          t.GetEffectiveShape(l), CLEARANCE,
                          t.m_Uuid.AsString())
        for fp in board.GetFootprints():
            for p in fp.Pads():
                for l in p.GetLayerSet().CuStack():
                    self._add(p.GetBoundingBox(), l, p.GetNetname(),
                              p.GetEffectiveShape(l), CLEARANCE)
                if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                    for l in (pcbnew.F_Cu, pcbnew.B_Cu):
                        self._add(p.GetBoundingBox(), l, "\0hole",
                                  p.GetEffectiveHoleShape(), HOLE_CLEARANCE)
        for d in board.GetDrawings():
            if d.GetLayer() == pcbnew.Edge_Cuts:
                for l in (pcbnew.F_Cu, pcbnew.B_Cu):
                    self._add(d.GetBoundingBox(), l, "\0edge",
                              d.GetEffectiveShape(), EDGE_CLEARANCE)
        self.keepouts = [z for z in board.Zones()
                         if z.GetIsRuleArea() and z.GetDoNotAllowTracks()]

    def _add(self, bb, layer, net, shape, clr, uid=None):
        x0, x1 = bb.GetLeft() / NM, bb.GetRight() / NM
        y0, y1 = bb.GetTop() / NM, bb.GetBottom() / NM
        item = (layer, net, shape, clr, uid)
        for gx in range(int(x0 // self.CELL), int(x1 // self.CELL) + 1):
            for gy in range(int(y0 // self.CELL), int(y1 // self.CELL) + 1):
                self.grid.setdefault((gx, gy), []).append(item)

    def clear(self, a, b, width: float, net: str, layer: int,
              exclude=frozenset()) -> bool:
        """True if a segment a-b of ``width`` on ``layer`` keeps clearance
        to everything that is not ``net`` (tracks whose uuid is in
        ``exclude`` are ignored: they are being moved too)."""
        seg = pcbnew.SEG(_nm(a), _nm(b))
        shape = pcbnew.SHAPE_SEGMENT(seg, int(round(width * NM)))
        r = width / 2 + 1.0
        seen = set()
        for gx in range(int((min(a[0], b[0]) - r) // self.CELL),
                        int((max(a[0], b[0]) + r) // self.CELL) + 1):
            for gy in range(int((min(a[1], b[1]) - r) // self.CELL),
                            int((max(a[1], b[1]) + r) // self.CELL) + 1):
                for item in self.grid.get((gx, gy), ()):
                    if id(item) in seen:
                        continue
                    seen.add(id(item))
                    l, n, sh, clr, uid = item
                    if l != layer or n == net or (uid and uid in exclude):
                        continue
                    if shape.Collide(sh, int(round(clr * NM))):
                        return False
        for z in self.keepouts:
            if z.IsOnLayer(layer) and z.Outline().Collide(seg, int(round(width / 2 * NM))):
                return False
        return True

    def culprits(self, a, b, width: float, net: str, layer: int,
                 exclude=frozenset()) -> List[str]:
        """Names of everything a segment a-b would violate clearance to:
        net names, or "<keepout>", "<edge>", "<npth>"."""
        seg = pcbnew.SEG(_nm(a), _nm(b))
        shape = pcbnew.SHAPE_SEGMENT(seg, int(round(width * NM)))
        r = width / 2 + 1.0
        out = set()
        for gx in range(int((min(a[0], b[0]) - r) // self.CELL),
                        int((max(a[0], b[0]) + r) // self.CELL) + 1):
            for gy in range(int((min(a[1], b[1]) - r) // self.CELL),
                            int((max(a[1], b[1]) + r) // self.CELL) + 1):
                for l, n, sh, clr, uid in self.grid.get((gx, gy), ()):
                    if l != layer or n == net or (uid and uid in exclude):
                        continue
                    if shape.Collide(sh, int(round(clr * NM))):
                        out.add({"\0edge": "<edge>", "\0hole": "<npth>"}.get(n, n or "<no net>"))
        for z in self.keepouts:
            if z.IsOnLayer(layer) and z.Outline().Collide(seg, int(round(width / 2 * NM))):
                out.add("<keepout>")
        return sorted(out)


def _geoms_clear(p, q) -> bool:
    """New copper of two group members keeps clearance."""
    for a, b, wa in p["geoms"]:
        sa = pcbnew.SHAPE_SEGMENT(pcbnew.SEG(_nm(a), _nm(b)), int(round(wa * NM)))
        for c, d, wb in q["geoms"]:
            sb = pcbnew.SHAPE_SEGMENT(pcbnew.SEG(_nm(c), _nm(d)), int(round(wb * NM)))
            if sa.Collide(sb, int(round(CLEARANCE * NM))):
                return False
    return True


class _Graph:
    """Chains of the current board, with handles back to the PCB_TRACKs."""

    def __init__(self, board, pads):
        self.board = board
        self.pads = pads
        self.objs = [t for t in board.GetTracks() if t.GetClass() == "PCB_TRACK"]
        self.recs = []
        for t in self.objs:
            l = t.GetLayer()
            self.recs.append({"start": _mm(t.GetStart()), "end": _mm(t.GetEnd()),
                              "width": t.GetWidth() / NM, "net": t.GetNetname(),
                              "layer": board.GetLayerName(l), "lid": l,
                              "start_in_pad": pads.hit(t.GetStart(), l),
                              "end_in_pad": pads.hit(t.GetEnd(), l)})
        self.vias = [{"pos": _mm(v.GetPosition()), "net": v.GetNetname(),
                      "d": v.GetWidth(pcbnew.F_Cu) / NM}
                     for v in board.GetTracks() if v.GetClass() == "PCB_VIA"]
        self.chains, self.nodes = trackgeom.build_chains(self.recs, self.vias)

    def pts(self, i, forward):
        r = self.recs[i]
        return (r["start"], r["end"]) if forward else (r["end"], r["start"])


def _set(obj, forward: bool, a, b):
    """Set chain-oriented endpoints a (chain start side) and b."""
    s, e = (a, b) if forward else (b, a)
    obj.SetStart(_nm(s))
    obj.SetEnd(_nm(e))


class Cleaner:
    def __init__(self, board):
        from .board import PadIndex          # local: avoid import cycle
        self.board = board
        self.PadIndex = PadIndex
        self.stats = {"micro_deleted": 0, "merged": 0, "jogs_straightened": 0,
                      "acute_fixed": 0, "passes": 0}
        self.blocked: List[dict] = []

    # -- helpers -------------------------------------------------------------
    def _end_ok(self, g, node_id, new_pt, net, layer) -> bool:
        """A terminal chain end may move only within its pad or via."""
        nd = g.nodes[node_id]
        if nd["in_pad"]:
            old = g.pads.pads_at(_nm(nd["pos"]), layer)
            return any(p.HitTest(_nm(new_pt), 0, layer) and p.GetNetname() == net
                       for p in old)
        for v in g.vias:
            if v["net"] == net and math.dist(v["pos"], nd["pos"]) <= v["d"] / 2 + 0.01:
                return math.dist(v["pos"], new_pt) <= v["d"] / 2 * 0.8
        return False

    @staticmethod
    def _bb(pts):
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        return (min(xs) - 1, min(ys) - 1, max(xs) + 1, max(ys) + 1)

    def _free(self, pts) -> bool:
        """No other change in this pass within 1 mm (obstacles are stale
        there)."""
        bb = self._bb(pts)
        return all(bb[2] < d[0] or d[2] < bb[0] or bb[3] < d[1] or d[3] < bb[1]
                   for d in self.dirty)

    def _mark(self, pts) -> None:
        self.dirty.append(self._bb(pts))

    # -- one pass ------------------------------------------------------------
    def run_pass(self) -> int:
        b = self.board
        pads = self.PadIndex(b)
        g = _Graph(b, pads)
        obs = Obstacles(b)
        self.dirty: List[tuple] = []
        self.pending: List[tuple] = []
        remove = set()
        changed = 0
        recs, objs = g.recs, g.objs

        # 1. micro segments: those collapsed by build_chains
        in_chain = {i for ch in g.chains for i, _ in ch["segs"]}
        for i, r in enumerate(recs):
            if i not in in_chain and math.dist(r["start"], r["end"]) < trackgeom.EPS:
                remove.add(i)
                self.stats["micro_deleted"] += 1
                changed += 1
        # free nodes where a micro segment was: corner to line intersection
        for ch in g.chains:
            segs = ch["segs"]
            for k in range(len(segs) - 1):
                i, fi = segs[k]
                j, fj = segs[k + 1]
                a0, a1 = g.pts(i, fi)
                b0, b1 = g.pts(j, fj)
                if math.dist(a1, b0) < 1e-6:
                    continue                    # already a shared point
                da, db = _unit((a1[0] - a0[0], a1[1] - a0[1])), \
                    _unit((b1[0] - b0[0], b1[1] - b0[1]))
                c = _intersect(a0, da, b0, db)
                if c is None:
                    continue                    # parallel offset: jog pass
                if (math.dist(c, a1) > 0.05 or math.dist(c, b0) > 0.05
                        or math.dist(a0, c) < MIN_SEG or math.dist(c, b1) < MIN_SEG):
                    continue
                if not self._free([a0, a1, b0, b1]):
                    continue
                if (obs.clear(a0, c, recs[i]["width"], ch["net"], recs[i]["lid"]) and
                        obs.clear(c, b1, recs[j]["width"], ch["net"], recs[j]["lid"])):
                    self._mark([a0, a1, b0, b1])
                    _set(objs[i], fi, a0, c)
                    _set(objs[j], fj, c, b1)
                    changed += 1

        # 0. redundant loops: a chain that leaves a pad and comes back into
        #    the same pad carries no connection; delete it
        for ch in g.chains:
            n0, n1 = g.nodes[ch["nodes"][0]], g.nodes[ch["nodes"][-1]]
            if not (n0["in_pad"] and n1["in_pad"]):
                continue
            lid = recs[ch["segs"][0][0]]["lid"]
            p0 = {p.m_Uuid.AsString() for p in pads.pads_at(_nm(n0["pos"]), lid)}
            p1 = {p.m_Uuid.AsString() for p in pads.pads_at(_nm(n1["pos"]), lid)}
            if p0 & p1 and not any(i in remove for i, _ in ch["segs"]):
                for i, _ in ch["segs"]:
                    remove.add(i)
                self.stats["loops_removed"] = self.stats.get("loops_removed", 0) + 1
                changed += 1

        # 2. collinear merge, 3. jogs, 4. composite acute
        for ch in g.chains:
            if any(i in remove for i, _ in ch["segs"]):
                continue
            segs = ch["segs"]
            net, lid = ch["net"], recs[segs[0][0]]["lid"]
            P = [g.pts(i, f) for i, f in segs]
            vec = [(q[0] - p[0], q[1] - p[1]) for p, q in P]
            lens = [math.hypot(*v) for v in vec]
            turns = [trackgeom.signed_turn(vec[k], vec[k + 1])
                     for k in range(len(segs) - 1)]
            k = 0
            while k < len(turns):
                i, fi = segs[k]
                j, fj = segs[k + 1]
                # 2. collinear merge (same width, straight through)
                mv = (P[k + 1][1][0] - P[k][0][0], P[k + 1][1][1] - P[k][0][1])
                if (abs(turns[k]) < 0.01 and i not in remove and j not in remove
                        and abs(recs[i]["width"] - recs[j]["width"]) < 1e-6
                        and abs(trackgeom.signed_turn(vec[k], mv)) < 0.01):
                    if self._free([P[k][0], P[k + 1][1]]):
                        self._mark([P[k][0], P[k + 1][1]])
                        _set(objs[i], fi, P[k][0], P[k + 1][1])
                        remove.add(j)
                        self.stats["merged"] += 1
                        changed += 1
                        k += 2
                        continue
                # 3. jog: turn k and k+1 are +-45 / -+45, middle seg k+1 short
                #    3b. hairpin: +-135 / -+135 round a middle shorter than
                #    the track width (trackgeom counts it as a kink); the
                #    outer segments are parallel, so it straightens the same
                #    way, the merged segment just starts behind the middle
                hairpin = (k + 1 < len(turns) and abs(abs(turns[k]) - 135) < 0.5
                           and abs(turns[k] + turns[k + 1]) < 0.5
                           and lens[k + 1] < trackgeom.JOG_MAX)
                if hairpin or (k + 1 < len(turns) and abs(abs(turns[k]) - 45) < 0.5
                               and abs(turns[k] + turns[k + 1]) < 0.5
                               and lens[k + 1] < trackgeom.JOG_MAX):
                    if self._jog(g, obs, ch, k, P, vec, lens, remove, hairpin):
                        self.stats["hairpins_fixed" if hairpin
                                   else "jogs_straightened"] = self.stats.get(
                            "hairpins_fixed" if hairpin else "jogs_straightened", 0) + 1
                        changed += 1
                        k += 3
                        continue
                # 4. composite acute: turns k..e (joined by segments shorter
                #    than the track width) that total more than 90 deg
                e, tot = k, turns[k]
                while e + 1 < len(turns) and lens[e + 1] < max(
                        recs[segs[x][0]]["width"] for x in (e, e + 1, e + 2)):
                    e += 1
                    tot += turns[e]
                # 3c. raw-acute bend that nets 45 or 90 deg (e.g. -180/+135
                #     round a 35 um spur, a hairpin kink): drop the interior
                #     and meet the two outer segments at their lines'
                #     intersection, as for a micro segment
                if (e > k and any(abs(x) > 90.5 for x in turns[k:e + 1])
                        and (abs(abs(tot) - 45) < 0.5 or abs(abs(tot) - 90) < 0.5)):
                    if self._corner(g, obs, ch, k, e, P, vec, lens, remove):
                        self.stats["hairpins_fixed"] = self.stats.get("hairpins_fixed", 0) + 1
                        changed += 1
                        k = e + 2
                        continue
                if abs(tot) > 90.5 and e > k:
                    if self._acute(g, obs, ch, k, e, tot, P, vec, lens, remove):
                        self.stats["acute_fixed"] += 1
                        changed += 1
                        k = e + 2
                        continue
                k += 1

        changed += self._group_stage(g, obs, remove)
        for i in sorted(remove):
            b.Delete(objs[i])
        self.stats["passes"] += 1
        return changed

    MAX_RUN = 5          # extra segments a jog straightening may drag along

    def _shift_run(self, g, ch, s, hv, step, P, vec, net, lid):
        """Shift seg ``s`` sideways by ``hv`` and, walking away from the jog
        (``step`` -1 = backwards for variant A, +1 = forwards for B), drag
        along further segments rigidly until a neighbour can absorb the move
        by sliding its corner along its own line, or the chain ends in a pad
        / via that still contains the shifted end.
        Returns (sets, geoms, far_point, run) or (None, reason)."""
        segs, recs = ch["segs"], g.recs
        run = [s]
        while True:
            last = run[-1]
            p0, p1 = P[last]
            q0, q1 = (p0[0] + hv[0], p0[1] + hv[1]), (p1[0] + hv[0], p1[1] + hv[1])
            node = ch["nodes"][last] if step < 0 else ch["nodes"][last + 1]
            far_new = q0 if step < 0 else q1
            nb = last + step
            if g.nodes[node]["terminal"] or not (0 <= nb < len(segs)):
                if self._end_ok(g, node, far_new, net, lid):
                    return run, None, far_new
                return None, "anchored: shifted end leaves its pad/via", None
            n0, n1 = P[nb]
            dn = _unit(vec[nb])
            c = _intersect(n0, dn, q0, _unit(vec[last]))
            if c is not None and math.dist(c, far_new) <= 2.0:
                newn = (n0, c) if step < 0 else (c, n1)
                v = (newn[1][0] - newn[0][0], newn[1][1] - newn[0][1])
                if math.hypot(*v) >= MIN_SEG and v[0] * dn[0] + v[1] * dn[1] > 0:
                    return run, (nb, newn), c
            if len(run) > self.MAX_RUN:
                return None, "run too long", None
            run.append(nb)              # drag the neighbour along

    def _jog_plans(self, g, ch, k, P, vec, lens, remove, hairpin=False):
        """Candidate straightenings of the jog whose middle is seg k+1:
        A moves seg k (and, if needed, segments before it) onto seg k+2's
        line; B moves seg k+2 (and segments after it) onto seg k's line.
        No clearance check here. Returns (plans, impossible reasons)."""
        segs, net = ch["segs"], ch["net"]
        recs, objs = g.recs, g.objs
        lid = recs[segs[k][0]]["lid"]
        lo, hi = max(0, k - 1 - self.MAX_RUN - 1), min(len(segs), k + 4 + self.MAX_RUN + 1)
        if any(segs[x][0] in remove for x in range(lo, hi)):
            return [], {"*": "busy"}
        w = recs[segs[k][0]]["width"]
        da = _unit(vec[k])
        pa_end, pb_start = P[k][1], P[k + 2][0]
        wv = (pb_start[0] - pa_end[0], pb_start[1] - pa_end[1])
        along = wv[0] * da[0] + wv[1] * da[1]
        h = (wv[0] - along * da[0], wv[1] - along * da[1])
        if along <= 0 and not hairpin:
            return [], {"*": "backtrack"}
        plans, impossible = [], {}
        for name, s, hv, step in (("A", k, h, -1), ("B", k + 2, (-h[0], -h[1]), 1)):
            run, nb_change, far_new = self._shift_run(g, ch, s, hv, step, P, vec, net, lid)
            if run is None:
                impossible[name] = nb_change      # the reason string
                continue
            m0, m1 = (far_new if len(run) == 1 else (P[k][0][0] + hv[0], P[k][0][1] + hv[1]),
                      P[k + 2][1]) if name == "A" else \
                     (P[k][0], far_new if len(run) == 1 else
                      (P[k + 2][1][0] + hv[0], P[k + 2][1][1] + hv[1]))
            if math.hypot(m1[0] - m0[0], m1[1] - m0[1]) < MIN_SEG:
                impossible[name] = "degenerate"
                continue
            wm = max(recs[segs[x][0]]["width"] for x in (k, k + 1, k + 2))
            keep = segs[k] if name == "A" else segs[k + 2]
            drop = [segs[k + 1][0], (segs[k + 2] if name == "A" else segs[k])[0]]
            sets = [(keep[0], keep[1], m0, m1, wm)]
            geoms = [(m0, m1, wm)]
            # rigidly dragged segments (all but the jog's own outer segment)
            for x in run[1:]:
                p0, p1 = P[x]
                q0 = (p0[0] + hv[0], p0[1] + hv[1])
                q1 = (p1[0] + hv[0], p1[1] + hv[1])
                if x == run[-1]:
                    if step < 0:
                        q0 = far_new
                    else:
                        q1 = far_new
                rw = recs[segs[x][0]]["width"]
                sets.append((segs[x][0], segs[x][1], q0, q1, rw))
                geoms.append((q0, q1, rw))
            if nb_change:
                ni, nf = segs[nb_change[0]]
                rw = recs[ni]["width"]
                sets.append((ni, nf, nb_change[1][0], nb_change[1][1], rw))
                geoms.append((nb_change[1][0], nb_change[1][1], rw))
            idx = set(run) | {k, k + 1, k + 2} | ({nb_change[0]} if nb_change else set())
            plans.append({
                "name": name, "net": net, "lid": lid, "w": w,
                "h": (round(hv[0], 4), round(hv[1], 4)),
                "dir": (round(da[0], 3), round(da[1], 3)),
                "geoms": geoms, "sets": sets, "drop": drop,
                "uids": {objs[segs[x][0]].m_Uuid.AsString() for x in idx},
                "segs": {segs[x][0] for x in idx},
                "pts": [p for gm in geoms for p in gm[:2]] + [P[k][0], P[k + 2][1]]})
        # C / D: if an outer segment ends in a pad or via, slide the jog's
        # diagonal into that terminal instead: one 45-deg turn remains and
        # the diagonal arrives at the pad/via (joints there are not bends).
        if hairpin:                       # C / D need a forward diagonal
            return plans, impossible
        dm = _unit(vec[k + 1])
        for name, term, line_pt, keep_i, drop_i in (
                ("C", ch["nodes"][k + 3], P[k][0], k, k + 2),
                ("D", ch["nodes"][k], P[k + 2][1], k + 2, k)):
            if not g.nodes[term]["terminal"]:
                continue
            tp = P[k + 2][1] if name == "C" else P[k][0]
            c = _intersect(line_pt, da, tp, dm)
            if c is None:
                impossible[name] = "parallel"
                continue
            if name == "C":
                g0, g1 = (P[k][0], c), (c, tp)
            else:
                g0, g1 = (tp, c), (c, P[k + 2][1])
            if min(math.dist(*g0), math.dist(*g1)) < MIN_SEG or \
                    (g0[1][0] - g0[0][0]) * da[0] + (g0[1][1] - g0[0][1]) * da[1] < 0 and name == "C":
                impossible[name] = "degenerate"
                continue
            wm = max(recs[segs[x][0]]["width"] for x in (k, k + 1, k + 2))
            straight, diag = (g0, g1) if name == "C" else (g1, g0)
            sets = [(segs[keep_i][0], segs[keep_i][1], straight[0], straight[1], wm),
                    (segs[k + 1][0], segs[k + 1][1], diag[0], diag[1], wm)]
            idx = {k, k + 1, k + 2}
            plans.append({
                "name": name, "net": net, "lid": lid, "w": w,
                "h": (0.0, 0.0), "dir": (round(da[0], 3), round(da[1], 3)),
                "geoms": [(g0[0], g0[1], wm), (g1[0], g1[1], wm)],
                "sets": sets, "drop": [segs[drop_i][0]],
                "uids": {objs[segs[x][0]].m_Uuid.AsString() for x in idx},
                "segs": {segs[x][0] for x in idx},
                "pts": [g0[0], g0[1], g1[1], P[k][0], P[k + 2][1]]})
        return plans, impossible

    def _apply(self, g, plan, remove):
        for i, f, a, b, w in plan["sets"]:
            _set(g.objs[i], f, a, b)
            g.objs[i].SetWidth(int(round(w * NM)))
        for i in plan["drop"]:
            remove.add(i)

    def _jog(self, g, obs, ch, k, P, vec, lens, remove, hairpin=False) -> bool:
        """Straighten the jog (or hairpin) whose middle is seg k+1 on its
        own, or queue it for the group stage (parallel jogs that must move
        together)."""
        plans, impossible = self._jog_plans(g, ch, k, P, vec, lens, remove, hairpin)
        def kind(r):
            if r.startswith("anchored"):
                return {"anchored": r}
            if r in ("degenerate", "parallel"):   # this variant has no geometry
                return {"geometric": r}
            return {"impossible": r}              # algorithm limit: not allowed
        variants = {n: kind(r) for n, r in impossible.items()}
        for pl in plans:
            if all(obs.clear(a, b, w, pl["net"], pl["lid"]) for a, b, w in pl["geoms"]):
                if not self._free(pl["pts"]):
                    return False          # retry next pass
                self._mark(pl["pts"])
                self._apply(g, pl, remove)
                return True
            nets = set()
            for a, b, w in pl["geoms"]:
                nets.update(obs.culprits(a, b, w, pl["net"], pl["lid"]))
            variants[pl["name"]] = {"clearance": sorted(nets)}
        mid = P[k + 1]
        rec = {"net": ch["net"], "layer": g.recs[ch["segs"][k][0]]["layer"],
               "pos": [round((mid[0][0] + mid[1][0]) / 2, 4),
                       round((mid[0][1] + mid[1][1]) / 2, 4)],
               "len": round(lens[k + 1], 4), "variants": variants}
        if hairpin:
            rec["hairpin"] = True
        self.pending.append((rec, plans))
        return False

    def _group_stage(self, g, obs, remove) -> int:
        """Move parallel jogs (same layer, direction and variant,
        mids within 3 mm of each other) together: each is checked against
        the board without the old copper of the group, and against the new
        copper of the other members."""
        applied = set()
        buckets: Dict[tuple, list] = {}
        for n, (rec, plans) in enumerate(self.pending):
            for pl in plans:
                buckets.setdefault((pl["lid"], pl["name"], pl["dir"]),
                                   []).append((n, pl))
        changed = 0
        for key, items in buckets.items():
            # proximity clusters
            uf = list(range(len(items)))

            def find(x):
                while uf[x] != x:
                    uf[x] = uf[uf[x]]
                    x = uf[x]
                return x
            for x in range(len(items)):
                for y in range(x + 1, len(items)):
                    px = self.pending[items[x][0]][0]["pos"]
                    py = self.pending[items[y][0]][0]["pos"]
                    if math.dist(px, py) < 3.0:
                        uf[find(y)] = find(x)
            clusters: Dict[int, list] = {}
            for x in range(len(items)):
                clusters.setdefault(find(x), []).append(items[x])
            for members in clusters.values():
                members = [(n, pl) for n, pl in members
                           if n not in applied and not (pl["segs"] & remove)]
                if len(members) < 2:
                    continue
                while len(members) >= 1:
                    excl = set().union(*(pl["uids"] for _, pl in members))
                    bad = None
                    for idx, (n, pl) in enumerate(members):
                        if not all(obs.clear(a, b, w, pl["net"], pl["lid"], excl)
                                   for a, b, w in pl["geoms"]):
                            bad = idx
                            break
                    if bad is None:
                        for x in range(len(members)):
                            for y in range(x + 1, len(members)):
                                px, py = members[x][1], members[y][1]
                                if px["net"] == py["net"]:
                                    continue
                                if not _geoms_clear(px, py):
                                    bad = y
                                    break
                            if bad is not None:
                                break
                    if bad is None:
                        break
                    members.pop(bad)
                if len(members) < 2:
                    continue
                pts = [p for _, pl in members for p in pl["pts"]]
                segsets = [pl["segs"] for _, pl in members]
                if any(segsets[x] & segsets[y] for x in range(len(segsets))
                       for y in range(x + 1, len(segsets))):
                    continue
                if not self._free(pts):
                    continue
                self._mark(pts)
                for n, pl in members:
                    self._apply(g, pl, remove)
                    applied.add(n)
                    self.stats["jogs_straightened_group"] = \
                        self.stats.get("jogs_straightened_group", 0) + 1
                    changed += 1
        for n, (rec, plans) in enumerate(self.pending):
            if n not in applied:
                self.blocked.append(rec)
        return changed

    def _corner(self, g, obs, ch, k, e, P, vec, lens, remove) -> bool:
        """Replace segments k+1..e by a plain corner where the lines of
        segments k and e+1 meet (both keep their direction)."""
        segs, net, recs, objs = ch["segs"], ch["net"], g.recs, g.objs
        if any(segs[x][0] in remove for x in range(k, e + 2)):
            return False
        da, db = _unit(vec[k]), _unit(vec[e + 1])
        c = _intersect(P[k][0], da, P[e + 1][1], db)
        if c is None:
            return False
        a0, b1 = P[k][0], P[e + 1][1]
        va, vb = (c[0] - a0[0], c[1] - a0[1]), (b1[0] - c[0], b1[1] - c[1])
        if (math.hypot(*va) < MIN_SEG or math.hypot(*vb) < MIN_SEG
                or va[0] * da[0] + va[1] * da[1] <= 0 or vb[0] * db[0] + vb[1] * db[1] <= 0
                or math.dist(c, P[k][1]) > 1.0):
            return False
        lid = recs[segs[k][0]]["lid"]
        w = max(recs[segs[x][0]]["width"] for x in range(k, e + 2))
        if not (obs.clear(a0, c, recs[segs[k][0]]["width"], net, lid)
                and obs.clear(c, b1, recs[segs[e + 1][0]]["width"], net, lid)):
            return False
        pts = [a0, c, b1]
        if not self._free(pts):
            return False
        self._mark(pts)
        _set(objs[segs[k][0]], segs[k][1], a0, c)
        _set(objs[segs[e + 1][0]], segs[e + 1][1], c, b1)
        for x in range(k + 1, e + 1):
            remove.add(segs[x][0])
        return True

    def _acute(self, g, obs, ch, k, e, tot, P, vec, lens, remove) -> bool:
        """Replace the interior of a composite bend (segments k+1..e, between
        outer segments k and e+1) by one middle segment of length >= width,
        turned 90 deg from seg k, so the bend becomes a 90 and a 45 deg turn
        separated by more than a track width."""
        segs, net = ch["segs"], ch["net"]
        recs, objs = g.recs, g.objs
        if any(segs[x][0] in remove for x in range(k, e + 2)):
            return False
        if abs(abs(tot) - 135) > 0.5:
            return False
        lid = recs[segs[k][0]]["lid"]
        w = max(recs[segs[x][0]]["width"] for x in range(k, e + 2))
        da, db = _unit(vec[k]), _unit(vec[e + 1])
        sg = 1.0 if tot > 0 else -1.0
        ang = math.atan2(da[1], da[0]) + math.radians(90 * sg)
        dm = (math.cos(ang), math.sin(ang))
        P1, P2 = P[k][1], P[e + 1][0]
        den = _cross(da, db)
        if abs(den) < 1e-9:
            return False
        for L in (w + 0.1, w + 0.2, 0.5):
            rhs = (L * dm[0] - (P2[0] - P1[0]), L * dm[1] - (P2[1] - P1[1]))
            al = _cross(rhs, db) / den
            be = _cross(da, rhs) / den
            if al < 0 or be < 0 or al > lens[k] - MIN_SEG or be > lens[e + 1] - MIN_SEG:
                continue
            n1 = (P1[0] - al * da[0], P1[1] - al * da[1])
            n2 = (P2[0] + be * db[0], P2[1] + be * db[1])
            new = [(P[k][0], n1), (n1, n2), (n2, P[e + 1][1])]
            if not all(obs.clear(a, b, w, net, lid) for a, b in new):
                continue
            pts = [P[k][0], P[e + 1][1], n1, n2]
            if not self._free(pts):
                return False
            self._mark(pts)
            _set(objs[segs[k][0]], segs[k][1], *new[0])
            _set(objs[segs[k + 1][0]], segs[k + 1][1], *new[1])
            _set(objs[segs[e + 1][0]], segs[e + 1][1], *new[2])
            for x in range(k + 2, e + 1):
                remove.add(segs[x][0])
            return True
        return False


def remove_dangling_vias(board) -> int:
    """Delete vias that join copper on at most one layer and whose net has
    no zone (e.g. a locked fanout via the router bypassed). If exactly one
    track led to such a via, it was a dead spur (its other end is in the pad
    the router reached anyway) and goes too; otherwise the tracks keep
    meeting at the same point."""
    zone_nets = {z.GetNetname() for z in board.Zones() if not z.GetIsRuleArea()}
    tracks = [t for t in board.GetTracks() if t.GetClass() == "PCB_TRACK"]
    gone = 0
    for v in [t for t in board.GetTracks() if t.GetClass() == "PCB_VIA"]:
        if v.GetNetname() in zone_nets:
            continue
        c, r = _mm(v.GetPosition()), v.GetWidth(pcbnew.F_Cu) / NM / 2
        layers = {t.GetLayer() for t in tracks if t.GetNetCode() == v.GetNetCode()
                  and min(math.dist(_mm(t.GetStart()), c), math.dist(_mm(t.GetEnd()), c)) <= r}
        pads = any(p.GetNetCode() == v.GetNetCode() and p.HitTest(v.GetPosition())
                   for fp in board.GetFootprints() for p in fp.Pads()
                   if p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH)
        if len(layers) <= 1 and not pads:
            ends = [t for t in tracks if t.GetNetCode() == v.GetNetCode()
                    and min(math.dist(_mm(t.GetStart()), c), math.dist(_mm(t.GetEnd()), c)) <= r]
            board.Delete(v)
            gone += 1
            # a lone stub that only led to the via is a dead spur: drop it
            if len(ends) == 1:
                s = ends[0]
                board.Delete(s)
                tracks.remove(s)
    return gone


def cleanup(board, max_passes: int = 40) -> dict:
    """Clean ``board`` in place, pass after pass, until a pass changes
    nothing. That last pass is a pure check: its jog records ("blocked")
    describe exactly the board as left, so nothing is changed silently.
    "converged" is False if ``max_passes`` ran out first. Dangling vias
    (copper on at most one layer, no zone on their net) are removed first."""
    dangling = remove_dangling_vias(board)
    c = Cleaner(board)
    c.stats["dangling_vias_removed"] = dangling
    converged = False
    for _ in range(max_passes):
        c.blocked = []
        if c.run_pass() == 0:
            converged = True
            break
    return {**c.stats, "converged": converged, "blocked": c.blocked}
