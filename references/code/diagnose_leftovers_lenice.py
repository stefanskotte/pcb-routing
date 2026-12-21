#!/usr/bin/env python3
"""Why each open connection of a routed board stays open (task 5R11): the evidence for "needs a placement change".

Run under KiCad's Python:
    .../python3 tools/diagnose_leftovers.py BOARD --workdir DIR [--only NET,NET] [--json OUT] [--md OUT]

BOARD is a board tools/route.py routed (its .kicad_pro beside it); it is only read.  KiCad's DRC finds the open
connections; for each open net, grid_route.diagnose_open reports, at both ends of each open airline, whether a
track can escape DIAG_ESCAPE_MM from the pad with the routed copper and with other nets' routed copper ignored, and
the corridor: the cheapest route with other nets' routed copper nearly free, its length, layers and vias, and the
nets (and layers) whose copper lies on it.  Classes: "pin-escape (fixed)" and "corridor (fixed)" (fixed copper,
pads, fan-out or frozen nets, block it: a placement matter), "pin-escape", "corridor" (routed copper blocks it: the
router's job), "routes clean".
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import route  # noqa: E402


def table(rows):
    out = ["| net | open | class | ends: escape (ignoring routed) | corridor mm | layers | vias | blockers (layers) |",
           "|---|---|---|---|---|---|---|---|"]
    for r in rows:
        ends = "; ".join(f"({e['xy'][0]:g}, {e['xy'][1]:g}) {'ok' if e['escape'] else 'BLOCKED'}"
                         f"{'' if e['escape'] else (' (ok)' if e['escape_ignoring_routed'] else ' (BLOCKED)')}"
                         for e in r["ends"])
        c = r["corridor"]
        blockers = ", ".join(f"{n} ({'/'.join(l)})" for n, l in sorted(c.get("blockers", {}).items(),
                                                                         key=lambda kv: (-len(kv[1]), kv[0]))[:6])
        more = len(c.get("blockers", {})) - 6
        out.append(f"| {r['net']} | {r['open']} | {r['class']} | {ends} | {c.get('length', '')} | "
                   f"{', '.join(c.get('layers', []))} | {c.get('vias', '')} | {blockers}{f' +{more}' if more > 0 else ''} |")
    return "\n".join(out) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("board", type=Path)
    ap.add_argument("--workdir", type=Path, required=True)
    ap.add_argument("--only", default="")
    ap.add_argument("--json", type=Path)
    ap.add_argument("--md", type=Path)
    args = ap.parse_args(argv)
    import pcbnew
    import grid_route
    args.workdir.mkdir(parents=True, exist_ok=True)
    left = route.drc_unconnected(args.board, args.workdir)
    route.seed_uuids(pcbnew, args.board.read_bytes())
    board = pcbnew.LoadBoard(str(args.board))
    ram = route.ram_nets(board)
    router, plans, order, frozen = route.router_from_board(board, pcbnew, ram)
    only = set(filter(None, args.only.split(",")))
    rows = []
    rank = {n: k for k, n in enumerate(order)}
    for net in sorted(left, key=lambda n: (rank.get(n, 1 << 30), n)):
        if only and net not in only:
            continue
        t0 = time.time()
        if net not in plans:
            rows.append({"net": net, "open": left[net], "ends": [], "corridor": {}, "class": "not routable (no plan)"})
            continue
        row = grid_route.diagnose_open(router, plans, net)
        row["drc_open"] = left[net]
        row["seconds"] = round(time.time() - t0, 1)
        rows.append(row)
        print(json.dumps(row), flush=True)
    router.close()
    if args.json:
        args.json.write_text(json.dumps(rows, indent=1), encoding="utf-8")
    if args.md:
        args.md.write_text(table(rows), encoding="utf-8")
    counts = {}
    for r in rows:
        counts[r["class"]] = counts.get(r["class"], 0) + 1
    print(json.dumps({"nets": len(rows), "classes": counts}), flush=True)


if __name__ == "__main__":
    main()
