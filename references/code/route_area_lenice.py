# Reference copy from ~/Devel/lenice/tools/route_area.py at 8d84343 (copied 2026-12-15; task 5R8 router code, review clean). Project-bound: adapt it, it does not run from here.
#!/usr/bin/env python3
"""Smoke test for one area of the board: route only the nets with a pad in it, and count what fails.

Run under KiCad's Python, which alone has pcbnew:
    /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/\
Current/bin/python3 tools/route_area.py BOARD [--area X0,Y0,X1,Y1] [--iterations N] [--out FILE]
                                       [--via-cost MM]

BOARD is an unrouted board from tools/build_pcb.py (for a placement try-out: tools/place.py --data FILE
--output CSV, then build_pcb.py --placement CSV --output BOARD); its .kicad_pro must sit beside it.  The steps are
route.py's (net classes, fan-out, planes, the stages in their order, negotiated congestion), but only for the nets
with a pad inside the area; every other net's pads and fan-out stay as obstacles.  Nets that only pass through the
area are left out, so the counts are a lower bound on the area's real load: use them to compare placements, not
as a forecast of a full run.  Prints, and writes as JSON to --out: connections, failing after the stages, the
negotiation history (iteration, nets in conflict, failing) and failing after it, with the failing nets.
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import route  # noqa: E402

CIA_AREA = (40.0, 20.0, 100.0, 60.0)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("board", type=Path)
    parser.add_argument("--area", default=",".join(f"{v:g}" for v in CIA_AREA))
    parser.add_argument("--iterations", type=int, default=8)
    parser.add_argument("--out", type=Path)
    parser.add_argument("--via-cost", type=float, help="grid_route.VIA_COST for this run (a try-out)")
    parser.add_argument("--save-state", type=Path,
                        help="write the copper after negotiation (JSON), for --from-state runs of the later steps")
    parser.add_argument("--from-state", type=Path,
                        help="skip the stages and negotiation: start from a --save-state file of the same board")
    parser.add_argument("--params", type=Path,
                        help="JSON {grid_route setting: value} for this run, e.g. {\"LAST_MILE\": 2}")
    args = parser.parse_args(argv)
    x0, y0, x1, y1 = (float(v) for v in args.area.split(","))

    import pcbnew
    import grid_route
    if args.via_cost is not None:
        grid_route.VIA_COST = args.via_cost
    params = grid_route.apply_params(json.loads(args.params.read_text(encoding="utf-8"))) if args.params else {}
    route.seed_uuids(pcbnew, args.board.read_bytes())
    board = pcbnew.LoadBoard(str(args.board))
    ram = route.ram_nets(board)
    if route.set_net_classes(args.board.with_suffix(".kicad_pro"), ram):
        raise SystemExit("net classes were not in the project file: written now, run again")
    if len(board.GetTracks()):
        raise SystemExit("board already has tracks: give an unrouted board")
    done, failed = route.fan_out(board, pcbnew)
    if failed:
        raise SystemExit(f"fan-out failed: {failed}")
    route.add_planes(board, pcbnew)
    route.fill_zones(board, pcbnew)
    router = grid_route.Router(board, route.net_rules(ram), default_rule=(route.TRACK_WIDTH, route.CLEARANCE),
                               via=(route.VIA_DIAMETER, route.VIA_DRILL), hole_to_hole=route.HOLE_TO_HOLE,
                               edge_clearance=route.EDGE_CLEARANCE, corner_radius=route.CORNER_RADIUS)
    route.forbid_hole_rings(router)
    plan_stages, plans = route.stages(board, router, ram)
    inside = set()
    for pad, net, _ in router.pads:
        p = pad.GetPosition()
        if x0 <= p.x / 1e6 <= x1 and y0 <= p.y / 1e6 <= y1:
            inside.add(net)
    plan_stages = [(name, [n for n in nets if n in inside], frozen) for name, nets, frozen in plan_stages]
    order = [n for _, nets, _ in plan_stages for n in nets]
    result = {"board": str(args.board), "area": [x0, y0, x1, y1], "params": params, "nets": len(order),
              "connections": sum(len(plans[n].clusters) - 1 for n in order), "stages": []}
    failing = {}
    t0 = time.time()
    if args.from_state:
        state = json.loads(args.from_state.read_text(encoding="utf-8"))
        for net, rec in sorted(state["frozen"].items()):
            router.add_routed(net, *grid_route.load_copper(rec))
        grid_route.freeze(router, sorted(state["frozen"]))
        for net, rec in sorted(state["routed"].items()):
            router.add_routed(net, *grid_route.load_copper(rec))
        result.update({k: v for k, v in state["result"].items() if k not in ("board", "params")})
        result["from_state"] = str(args.from_state)
        left = {n: v for n, v in state["left"].items()}
        finish(args, router, plans, order, left, result, t0)
        return
    for name, nets, frozen in plan_stages:
        for k, net in enumerate(nets, 1):
            if k % grid_route.PROGRESS_EVERY == 0:
                print(f"stage {name}: {k} of {len(nets)} nets, {time.time() - t0:.0f} s", flush=True)
            res = grid_route.route_net(router, plans[net])
            if res["failed"]:
                failing[net] = len(res["failed"])
        if frozen:
            grid_route.freeze(router, nets)
        result["stages"].append([name, len(nets), sum(failing.get(n, 0) for n in nets)])
    result["failing_after_stages"] = sum(failing.values())
    result["vias_after_stages"] = sum(len(rec["vias"]) for rec in router.routed.values())
    result["stage_seconds"] = round(time.time() - t0, 1)
    print(json.dumps(result), flush=True)
    frozen_nets = {n for _, nets, fz in plan_stages if fz for n in nets}
    queue = [n for n in order if n in failing and n not in frozen_nets]
    rip = grid_route.negotiate(router, plans, order, queue, iterations=args.iterations)
    result["negotiation"] = rip["history"]
    result["failing"] = dict(sorted(rip["left"].items()))
    result["failing_after"] = sum(rip["left"].values())
    result["vias"] = sum(len(rec["vias"]) for rec in router.routed.values())
    result["seconds"] = round(time.time() - t0, 1)
    if args.save_state:
        args.save_state.write_text(json.dumps({
            "routed": router.routed, "frozen": getattr(router, "frozen", {}), "left": rip["left"],
            "result": result}), encoding="utf-8")
    finish(args, router, plans, order, dict(rip["left"]), result, t0)


def finish(args, router, plans, order, left, result, t0):
    """The steps after negotiation (last-mile rip-up, via optimiser: each when its setting is on), then the
    result."""
    import grid_route
    frozen = sorted(getattr(router, "frozen", {}))
    if grid_route.LAST_MILE:
        t1 = time.time()
        lm = grid_route.last_mile(router, plans, order, left, frozen)
        left = lm["left"]
        result["last_mile"] = {"failing_after": sum(left.values()), "kept": [r for r in lm["rows"] if r[5]],
                               "tries": len(lm["rows"]), "seconds": round(time.time() - t1, 1)}
    if grid_route.VIA_OPT_COST:
        t1 = time.time()
        result["via_opt"] = grid_route.optimise_vias(router, plans, order, left, frozen)
        result["via_opt"]["seconds"] = round(time.time() - t1, 1)
    if grid_route.LAST_MILE or grid_route.VIA_OPT_COST:
        result["failing"] = dict(sorted(left.items()))
        result["failing_final"] = sum(left.values())
        result["vias_final"] = sum(len(rec["vias"]) for rec in router.routed.values())
        result["seconds_final"] = round(time.time() - t0, 1)
    router.close()
    print(json.dumps(result), flush=True)
    if args.out:
        args.out.write_text(json.dumps(result, indent=1), encoding="utf-8")


if __name__ == "__main__":
    main()
