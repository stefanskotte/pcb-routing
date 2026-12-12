# Part of the pcb-routing skill. Source: lenice tools/trackgeom.py (itself ralice's plus additions), copied 2026-12-12. Change it here first.
"""Track geometry rules (45-degree routing), vendored from ralice tools/kigen/trackgeom.py (the owner's reference
implementation, copied 2026-12-10); `bends90` from webadf .bench/rev-d/geom.py and `staircases` after ralice
dropin_geom.staircases (hw/dropin/LAYOUT_NOTES.md, "Staircases") are added below the original.

Pure-Python track geometry analysis. Shared by ``board.angle_report`` / ``trackclean`` (KiCad Python) and the
tests (project venv), so both apply exactly the same rules. Units are mm.

Input records (dicts) as produced by ``board.dump``::

    track: {"start": [x, y], "end": [x, y], "width": w, "net": n,
            "layer": l, "start_in_pad": bool, "end_in_pad": bool}
    via:   {"pos": [x, y], "net": n, "d": diameter}

Rules
-----
* Segments shorter than ``EPS`` (10 um) are collapsed: their two ends become
  one node. Endpoints closer than ``EPS`` are clustered into one node
  (by distance, not by rounding).
* A node is *terminal* if it is inside a pad (pad.HitTest on the track's
  own layer, done by the dumper), on a via of the same net, or does not
  have exactly two segments. Turns are only measured at non-terminal nodes.
* Chains run between terminal nodes. Along a chain, consecutive turns
  separated by a segment shorter than the track width are one *bend*; the
  signed turns of a bend are summed.
* off45:  a segment not at a multiple of 45 deg (+-tol).
* acute:  a bend whose total turn exceeds 90 deg.
* kinks:  a bend whose total turn is not 0, 45 or 90 deg (+-tol), and every
  *hairpin*: a merged bend (total <= 90) that contains a raw turn of more
  than 90 deg, e.g. +135/-135 round a 0.05 mm middle segment. The merge
  sums such a pair to 0 deg, which hid it; in copper it is a tiny offset,
  but on the raw segments it is two acute corners (final re-review).
  Hairpin records carry ``"hairpin": True``.
* jogs:   a +45/-45 (or -45/+45) pair of turns whose middle segment is
  shorter than ``JOG_MAX`` (0.5 mm).
"""
from __future__ import annotations

import math
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

EPS = 0.01          # 10 um
JOG_MAX = 0.5
TOL = 0.5           # degrees

Point = Tuple[float, float]


def off45(dx: float, dy: float) -> float:
    a = math.degrees(math.atan2(dy, dx)) % 45.0
    return min(a, 45.0 - a)


def signed_turn(u: Point, v: Point) -> float:
    """Signed direction change (deg) going along u then v."""
    a = math.degrees(math.atan2(v[1], v[0]) - math.atan2(u[1], u[0]))
    return (a + 180.0) % 360.0 - 180.0


class _UF:
    def __init__(self, n: int):
        self.p = list(range(n))

    def find(self, a: int) -> int:
        while self.p[a] != a:
            self.p[a] = self.p[self.p[a]]
            a = self.p[a]
        return a

    def union(self, a: int, b: int) -> None:
        ra, rb = self.find(a), self.find(b)
        if ra != rb:
            self.p[rb] = ra


def build_chains(tracks: Sequence[dict], vias: Sequence[dict], eps: float = EPS):
    """Return (chains, nodes) per the module rules.

    chains: list of {"net", "layer", "segs": [(track_index, forward), ...],
    "nodes": [node ids along the chain]}. nodes: {node id: {"pos", "terminal"}}.
    Collapsed (< eps) tracks appear in no chain."""
    pts: List[Point] = []
    owner: List[Tuple[int, int]] = []          # (track index, 0 start / 1 end)
    for i, t in enumerate(tracks):
        for k, key in enumerate(("start", "end")):
            pts.append((float(t[key][0]), float(t[key][1])))
            owner.append((i, k))
    uf = _UF(len(pts))
    grid: Dict[tuple, List[int]] = {}
    for idx, (x, y) in enumerate(pts):
        t = tracks[owner[idx][0]]
        gx, gy = int(math.floor(x / eps)), int(math.floor(y / eps))
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for j in grid.get((t["net"], t["layer"], gx + dx, gy + dy), ()):
                    if math.dist(pts[j], (x, y)) < eps:
                        uf.union(idx, j)
        grid.setdefault((t["net"], t["layer"], gx, gy), []).append(idx)
    collapsed = set()
    for i, t in enumerate(tracks):
        if math.dist(t["start"], t["end"]) < eps:
            uf.union(2 * i, 2 * i + 1)
            collapsed.add(i)
    node_of = [uf.find(i) for i in range(len(pts))]

    via_idx: Dict[str, List[Tuple[Point, float]]] = {}
    for v in vias:
        via_idx.setdefault(v["net"], []).append((tuple(v["pos"]), v["d"] / 2))

    nodes: Dict[int, dict] = {}
    adj: Dict[int, List[Tuple[int, bool]]] = {}
    for idx, n in enumerate(node_of):
        i, k = owner[idx]
        t = tracks[i]
        nd = nodes.setdefault(n, {"pos": pts[idx], "in_pad": False,
                                  "net": t["net"], "layer": t["layer"]})
        if t.get("start_in_pad" if k == 0 else "end_in_pad"):
            nd["in_pad"] = True
        if i not in collapsed:
            adj.setdefault(n, []).append((i, k == 0))   # forward if leaving start
    for n, nd in nodes.items():
        on_via = any(math.dist(nd["pos"], c) <= r + eps
                     for c, r in via_idx.get(nd["net"], ()))
        nd["terminal"] = nd["in_pad"] or on_via or len(adj.get(n, ())) != 2

    used = set()
    chains = []

    def other(i: int, forward: bool) -> int:
        return node_of[2 * i + 1] if forward else node_of[2 * i]

    def walk(start: int, i: int, forward: bool):
        segs, ns = [], [start]
        cur = start
        while True:
            used.add(i)
            segs.append((i, forward))
            nxt = other(i, forward)
            ns.append(nxt)
            if nodes[nxt]["terminal"] or nxt == start:
                break
            cand = [(j, f) for j, f in adj[nxt] if j not in used]
            if not cand:
                break
            i, forward = cand[0]
            cur = nxt
        t = tracks[segs[0][0]]
        chains.append({"net": t["net"], "layer": t["layer"], "segs": segs,
                       "nodes": ns})

    for n, nd in nodes.items():
        if nd["terminal"]:
            for i, f in adj.get(n, ()):
                if i not in used:
                    walk(n, i, f)
    for n in nodes:                       # loops with no terminal node
        for i, f in adj.get(n, ()):
            if i not in used:
                walk(n, i, f)
    return chains, nodes


def _vec(t: dict, forward: bool) -> Point:
    (x0, y0), (x1, y1) = t["start"], t["end"]
    return (x1 - x0, y1 - y0) if forward else (x0 - x1, y0 - y1)


def analyse(tracks: Sequence[dict], vias: Sequence[dict], tol: float = TOL,
            jog_max: float = JOG_MAX) -> Dict[str, list]:
    """Violations per the module rules: {"off45", "acute", "kinks", "jogs"},
    each a list of dicts with net/layer/pos (and turn or length)."""
    out = {"off45": [], "acute": [], "kinks": [], "jogs": []}
    for t in tracks:
        if math.dist(t["start"], t["end"]) >= EPS and off45(
                t["end"][0] - t["start"][0], t["end"][1] - t["start"][1]) > tol:
            out["off45"].append({"net": t["net"], "layer": t["layer"],
                                 "pos": list(t["start"])})
    chains, nodes = build_chains(tracks, vias)
    for ch in chains:
        segs = ch["segs"]
        vecs = [_vec(tracks[i], f) for i, f in segs]
        lens = [math.hypot(*v) for v in vecs]
        widths = [tracks[i]["width"] for i, _ in segs]
        turns = [signed_turn(vecs[k], vecs[k + 1]) for k in range(len(segs) - 1)]
        # turn k is at node k+1, between seg k and seg k+1
        k = 0
        while k < len(turns):
            total, start = turns[k], k
            while (k + 1 < len(turns)
                   and lens[k + 1] < max(widths[k + 1], widths[k], widths[k + 2])):
                k += 1
                total += turns[k]
            pos = nodes[ch["nodes"][start + 1]]["pos"]
            rec = {"net": ch["net"], "layer": ch["layer"], "pos": list(pos),
                   "turn": round(total, 2),
                   "parts": [round(x, 1) for x in turns[start:k + 1]]}
            a = abs(total)
            if a > 90 + tol:
                out["acute"].append(rec)
            elif any(abs(x) > 90 + tol for x in turns[start:k + 1]):
                rec["hairpin"] = True
                rec["len"] = round(min(lens[start + 1:k + 1]), 4)
                out["kinks"].append(rec)
            elif not (a < tol or abs(a - 45) < tol or abs(a - 90) < tol):
                out["kinks"].append(rec)
            k += 1
        for k in range(len(turns) - 1):
            if (abs(abs(turns[k]) - 45) < tol and abs(turns[k] + turns[k + 1]) < tol
                    and lens[k + 1] < jog_max):
                a = nodes[ch["nodes"][k + 1]]["pos"]
                b = nodes[ch["nodes"][k + 2]]["pos"]
                out["jogs"].append({"net": ch["net"], "layer": ch["layer"],
                                    "pos": [round((a[0] + b[0]) / 2, 4),
                                            round((a[1] + b[1]) / 2, 4)],
                                    "len": round(lens[k + 1], 4)})
    return out


def counts(report: Dict[str, list]) -> Dict[str, int]:
    return {k: len(v) for k, v in report.items()}


# ---- additions (lenice) ---------------------------------------------------------------------------------------------
STAIR_SEG_MAX = 1.0     # a staircase: 3+ bends of one chain whose runs between them are each under this (mm)


def _merged_bends(tracks, chains, nodes):
    """Per chain: [(total turn, node position, index of first turn)] with trackgeom's width merging."""
    out = []
    for ch in chains:
        segs = ch["segs"]
        vecs = [_vec(tracks[i], f) for i, f in segs]
        lens = [math.hypot(*v) for v in vecs]
        widths = [tracks[i]["width"] for i, _ in segs]
        turns = [signed_turn(vecs[k], vecs[k + 1]) for k in range(len(segs) - 1)]
        bends = []
        k = 0
        while k < len(turns):
            total, start = turns[k], k
            while k + 1 < len(turns) and lens[k + 1] < max(widths[k + 1], widths[k], widths[k + 2]):
                k += 1
                total += turns[k]
            bends.append((total, nodes[ch["nodes"][start + 1]]["pos"], start, k))
            k += 1
        out.append((ch, lens, bends))
    return out


def full_report(tracks: Sequence[dict], vias: Sequence[dict], tol: float = TOL) -> Dict[str, list]:
    """analyse() plus "bends90" (a merged bend of 90 degrees: mitre it), "hairpins" (the kinks flagged as
    hairpins, listed again on their own), "staircases" (3 or more consecutive bends of a chain, each run
    between them under STAIR_SEG_MAX) and "short_runs" (two consecutive bends of a chain with less than JOG_MAX,
    0.5 mm, of run between them, whichever way they turn: the owner's Addendum 2 rule, which also catches the
    "compact 90", two same-way 45s round a leg between the track width and 0.5 mm, that the other rules miss)."""
    out = analyse(tracks, vias, tol)
    out["hairpins"] = [k for k in out["kinks"] if k.get("hairpin")]
    out["bends90"], out["staircases"], out["short_runs"] = [], [], []
    chains, nodes = build_chains(tracks, vias)
    for ch, lens, bends in _merged_bends(tracks, chains, nodes):
        turning = [b for b in bends if abs(b[0]) >= tol]
        for prev, cur in zip(turning, turning[1:]):
            run = sum(lens[prev[3] + 1:cur[2] + 1])
            if run < JOG_MAX - 1e-6:          # float noise: a run of exactly 0.5 mm is not short
                out["short_runs"].append({"net": ch["net"], "layer": ch["layer"], "len": round(run, 4),
                                          "turns": [round(prev[0], 1), round(cur[0], 1)],
                                          "pos": [round(c, 4) for c in cur[1]]})
        for total, pos, _, _ in bends:
            if abs(abs(total) - 90) < tol:
                out["bends90"].append({"net": ch["net"], "layer": ch["layer"],
                                       "pos": [round(c, 4) for c in pos]})
        real = [b for b in bends if abs(b[0]) >= tol]
        run = [real[0]] if real else []
        for prev, cur in zip(real, real[1:]):
            between = sum(lens[prev[3] + 1:cur[2] + 1])
            if between < STAIR_SEG_MAX:
                run.append(cur)
            else:
                if len(run) >= 3:
                    out["staircases"].append({"net": ch["net"], "layer": ch["layer"], "bends": len(run),
                                              "pos": [round(c, 4) for c in run[0][1]]})
                run = [cur]
        if len(run) >= 3:
            out["staircases"].append({"net": ch["net"], "layer": ch["layer"], "bends": len(run),
                                      "pos": [round(c, 4) for c in run[0][1]]})
    return out


def per_net(tracks: Sequence[dict], vias: Sequence[dict], tol: float = TOL) -> Dict[str, Dict[str, int]]:
    """{net: {"segments": n, "bends": merged bends with a turn}}: the before/after measure of the cleanup."""
    out: Dict[str, Dict[str, int]] = {}
    for t in tracks:
        if math.dist(t["start"], t["end"]) >= EPS:
            out.setdefault(t["net"], {"segments": 0, "bends": 0})["segments"] += 1
    chains, nodes = build_chains(tracks, vias)
    for ch, _, bends in _merged_bends(tracks, chains, nodes):
        rec = out.setdefault(ch["net"], {"segments": 0, "bends": 0})
        rec["bends"] += sum(1 for b in bends if abs(b[0]) >= tol)
    return out
