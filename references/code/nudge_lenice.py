#!/usr/bin/env python3
"""Part nudges: close an open connection by moving a small part a little (task 5R11; owner 2026-12-18: "scripted
part nudges inside the placement rules").

Run under KiCad's Python:
    .../python3 tools/nudge.py BASE_BOARD --workdir DIR --nets NET,NET [--params FILE] [--max-tries N] [--out JSON]

BASE_BOARD is a board tools/route.py routed from the default variant's placement; it is only read.  For each net
named (an open connection the leftover diagnosis found: a pin escape or a short corridor), the small parts
(Placer.nudgeable) with a pad within NUDGE_RADIUS of the open airline's ends are each tried at the steps in
NUDGE_STEPS (mm along x and y) and the rotations in NUDGE_ROTATIONS, nearest part and smallest move first.  A
candidate is only tried when Placer.nudge_ok passes (courtyards, keep-outs, escape rings, the decap 5 mm rule).
A try moves the part, with its own fan-out, on a copy of the routed board (move_on_board), keeps the routed copper
except the nets the move touches (the part's own nets, and any net whose tracks or vias no longer clear the moved
copper), routes those and the open net again (last-mile settings from --params), and runs
KiCad's DRC.  A try is kept when DRC's unconnected count falls and DRC has no error; later tries carry the kept
nudges (each rebuilt from the base board, so a try's result never depends on an earlier try's routing).  Writes the nudges ({ref: [x, y, rot, side]}) and every try to --out: the nudges go into the
variant's "local"/"nudges" data (tools/place_data.json), so the placement and the board can be rebuilt.
Deterministic: every order is by distance, then reference.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import route  # noqa: E402

NUDGE_RADIUS = 3.0             # mm from an open airline's end to a candidate part's nearest pad
NUDGE_STEPS = (0.25, 0.5, 1.0)  # mm, along +-x and +-y
NUDGE_ROTATIONS = ()           # rotations: not yet (a rotated part's fan-out would need re-making)
NUDGE_PARTS = 4                # nearest parts tried per open net


def placer_for(variant):
    """The Placer holding the variant's placement (as place.py makes it), and the placement {ref: row}."""
    import random
    import place
    data = place.variant_data(json.loads(place.DATA.read_text(encoding="utf-8")), variant)
    local = data["local"]
    base = place.read_placement(place.output_for(local["base"]))
    parts, nets, meta = place.load_design(None)
    pl = place.Placer(parts, nets, meta, data, place.read_fixed(), random.Random(place.DEFAULT_SEED))
    import contextlib
    import io
    with contextlib.redirect_stderr(io.StringIO()):
        pl.run_local(base, local, place.changed_footprints(parts, local))
        pl.apply_nudges(local.get("nudges", {}))
    return pl


def candidates(pl, ends, frozen_nets):
    """[(distance, ref, x, y, rot, side, move mm)] nudge candidates near the airline ends (mm points), nearest
    part first, then the smallest move; each passes nudge_ok."""
    near = []
    for part in pl.parts.values():
        if not pl.nudgeable(part) or set(part.nets) & frozen_nets:
            continue
        pads = pl.pads_abs(part)
        d = min(math.hypot(px - ex, py - ey) for px, py in pads.values() for ex, ey in ends) if pads else 1e9
        if d <= NUDGE_RADIUS:
            near.append((round(d, 3), part.ref))
    out = []
    for d, ref in sorted(near)[:NUDGE_PARTS]:
        part = pl.parts[ref]
        moves = [(step, part.x + sx * step, part.y + sy * step, part.rot)
                 for step in NUDGE_STEPS for sx, sy in ((1, 0), (-1, 0), (0, 1), (0, -1))]
        moves += [(0.0, part.x, part.y, (part.rot + r) % 360) for r in NUDGE_ROTATIONS]
        for step, x, y, rot in sorted(moves, key=lambda m: (m[0], m[1], m[2], m[3])):
            x, y = pl.snap(x), pl.snap(y)
            if pl.nudge_ok(part, x, y, rot, part.side):
                out.append((d, ref, x, y, rot, part.side, step))
    return out


def move_on_board(board, pcbnew, nudges):
    """Move each nudged footprint of a routed board to its new spot, with its own fan-out (the locked stubs that
    start in its pads and the locked vias at their far ends), so the rest of the board's fixed copper is exactly as
    route.py made it (d42-n2: a rebuilt board's fan-out differed from the routed one's, and 514 nets clashed).  A
    rotation turns the fan-out round the footprint's position."""
    nm = 1e6
    for fp in sorted(board.GetFootprints(), key=lambda f: f.GetReference()):
        ref = fp.GetReference()
        if ref not in nudges:
            continue
        x, y, rot, side = nudges[ref]
        old = fp.GetPosition()
        pads = list(fp.Pads())
        stubs, vias = [], []
        locked = [t for t in board.GetTracks() if t.IsLocked()]
        for t in locked:
            if t.GetClass() == "PCB_VIA":
                continue
            for end, far in ((t.GetStart(), t.GetEnd()), (t.GetEnd(), t.GetStart())):
                if any(p.GetNetname() == t.GetNetname() and p.HitTest(end) for p in pads):
                    stubs.append(t)
                    vias += [v for v in locked if v.GetClass() == "PCB_VIA" and v.GetNetname() == t.GetNetname()
                             and (v.GetPosition() - far).EuclideanNorm() < 1000]
                    break
        new = pcbnew.VECTOR2I(int(round(x * nm)), int(round(y * nm)))
        fp.SetPosition(new)

        def moved_point(pt):
            return pcbnew.VECTOR2I(pt.x - old.x + new.x, pt.y - old.y + new.y)
        for t in stubs:
            t.SetStart(moved_point(t.GetStart()))
            t.SetEnd(moved_point(t.GetEnd()))
        for v in {id(v): v for v in vias}.values():
            v.SetPosition(moved_point(v.GetPosition()))


def evaluate(base_board, nudges, moved, work, project, target_nets, log):
    """Copy the routed base board, move the nudged parts on it (move_on_board), take the router's copper off and
    put it back less the nets the move touches, route those and the target nets again, save and DRC it.
    Returns (DRC counts, board path, ripped nets)."""
    import pcbnew
    import grid_route
    work.mkdir(parents=True, exist_ok=True)
    board_path = work / "2000ATX.kicad_pcb"
    board_path.write_bytes(Path(base_board).read_bytes())
    (work / "2000ATX.kicad_pro").write_bytes(project.read_bytes())
    route.seed_uuids(pcbnew, board_path.read_bytes())
    board = pcbnew.LoadBoard(str(board_path))
    ram = route.ram_nets(board)
    move_on_board(board, pcbnew, nudges)
    route.fill_zones(board, pcbnew)
    router, plans, order, frozen = route.router_from_board(board, pcbnew, ram)
    # the moved parts' own nets go again, and any net whose copper no longer clears the new fixed copper (the moved
    # pads and their fan-out); nothing else (d42-n1: ripping every net within 4 mm of the part took 116 nets and
    # hours a try)
    part_nets = set()
    for fp in board.GetFootprints():
        if fp.GetReference() in moved:
            part_nets |= {p.GetNetname() for p in fp.Pads() if p.GetNetname()}
    rip = {n for n in part_nets if n in router.routed}
    margins = grid_route.margins_um()
    for net in sorted(router.routed):
        if net in rip:
            continue
        rec = router.routed[net]
        if not all(router.track_ok(net, k, a, b) for k, a, b in rec["segs"]):
            rip.add(net)
            continue
        _, rv = router.reqs(net)
        for i, j in rec["vias"]:
            if any(router.core.g_seg_free(router.g, router.net_id(net), rv, *margins, router.excess_um(net), k,
                                          i, j, i, j) != 1 for k in range(len(grid_route.ROUTE_LAYERS))):
                rip.add(net)
                break
    rip -= set(frozen)
    rank = {n: k for k, n in enumerate(order)}
    router.rip(sorted(rip))
    left = {}
    for net in sorted(rip | (set(target_nets) - set(frozen)), key=lambda n: (rank.get(n, 1 << 30), n)):
        if net not in plans:
            continue
        if net in router.routed:
            router.rip([net])
        res = grid_route.route_net(router, plans[net], windows=grid_route.LAST_MILE_WINDOWS)
        if res["failed"]:
            left[net] = len(res["failed"])
    if left and grid_route.LAST_MILE:
        left = grid_route.last_mile(router, plans, order, left, frozen, log=lambda *a: None)["left"]
    route.write_routed(board, router)
    router.close()
    route.fill_zones(board, pcbnew)
    route.save(board, pcbnew, board_path)
    counts = route.drc_counts(board_path, work)
    log(f"  ripped {len(rip)} nets, router left {left}, DRC {counts.get('unconnected')} open, "
        f"errors {counts.get('errors')}")
    return counts, board_path, sorted(rip)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("board", type=Path)
    ap.add_argument("--workdir", type=Path, required=True)
    ap.add_argument("--nets", required=True)
    ap.add_argument("--params", type=Path)
    ap.add_argument("--max-tries", type=int, default=12)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args(argv)
    import pcbnew
    import grid_route
    import place
    if args.params:
        grid_route.apply_params(json.loads(args.params.read_text(encoding="utf-8")))
    log = lambda m: print(m, flush=True)       # noqa: E731
    args.workdir.mkdir(parents=True, exist_ok=True)
    project = args.board.with_suffix(".kicad_pro")
    base_drc = route.drc_counts(args.board, args.workdir)
    best = base_drc["unconnected"]
    log(f"base: {best} open, errors {base_drc.get('errors')}")
    route.seed_uuids(pcbnew, args.board.read_bytes())
    base_board = pcbnew.LoadBoard(str(args.board))
    ram = route.ram_nets(base_board)
    router, plans, order, frozen = route.router_from_board(base_board, pcbnew, ram)
    targets = [n for n in args.nets.split(",") if n]
    ends = {}
    for net in targets:
        d = grid_route.diagnose_open(router, plans, net)
        ends[net] = [tuple(e["xy"]) for e in d["ends"]]
        log(f"{net}: {d['class']}, ends {ends[net]}")
    router.close()
    pl = placer_for(place.DEFAULT_VARIANT)
    frozen_nets = set(frozen)
    nudges, rows, tries = {}, [], 0
    for net in targets:
        if not ends[net]:
            continue
        for d, ref, x, y, rot, side, step in candidates(pl, ends[net], frozen_nets):
            if tries >= args.max_tries:
                break
            tries += 1
            part = pl.parts[ref]
            trial = dict(nudges)
            trial[ref] = [x, y, rot, side]
            moved = {r: ((pl.parts[r].x, pl.parts[r].y), (v[0], v[1])) for r, v in trial.items()}
            t0 = time.time()
            log(f"try {tries}: {net}: {ref} ({part.x:g}, {part.y:g}, {part.rot}) -> ({x:g}, {y:g}, {rot})")
            counts, board_path, ripped = evaluate(args.board, trial, moved, args.workdir / f"try{tries}", project,
                                                  targets, log)
            keep = (not counts.get("failed") and not counts.get("errors")
                    and counts.get("unconnected", 1 << 30) < best)
            rows.append({"net": net, "ref": ref, "to": [x, y, rot, side], "step": step, "ripped": len(ripped),
                         "open": counts.get("unconnected"), "errors": counts.get("errors"), "kept": keep,
                         "seconds": round(time.time() - t0, 1)})
            if keep:
                best = counts["unconnected"]
                nudges = trial
                log(f"  kept: {best} open")
                break
    result = {"base_open": base_drc["unconnected"], "open": best, "nudges": nudges, "tries": rows}
    if args.out:
        args.out.write_text(json.dumps(result, indent=1), encoding="utf-8")
    log(json.dumps({k: result[k] for k in ("base_open", "open", "nudges")}))


if __name__ == "__main__":
    main()
