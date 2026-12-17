#!/usr/bin/env python3
"""Map a board's unrouted connections on a grid, to find where placement is too tight.

    python3 leftover_grid.py BOARD.kicad_pcb [--grid 10] [--top 15]
    python3 leftover_grid.py DRC.json         [--grid 10] [--top 15]

With a board, it runs `kicad-cli pcb drc --format json` into a temporary folder; set KICAD_CLI if kicad-cli is
not on PATH or in the macOS app.  With a .json, it reads a DRC report you already have.  Each unconnected item
is binned by the midpoint of its two ends.  The cells holding the most leftovers are printed, with their nets.

A cluster (several leftovers in one or two cells) is a placement problem: spread that spot locally, rank the
spread against the old placement with the same smoke test, and only then run the whole board again.

Each cell also shows the median airline (the straight distance between a leftover's two ends).  A cell whose
leftovers are long airlines (over three cells) only has their midpoints in it: that is traffic passing through,
not a crowded spot, and a spread there does little (lenice 5R11: 15 leftovers, median airline 54 mm; escape rings
there gave the same window smoke with 7 % more vias).
Plain Python; reads only.
"""
import argparse
import collections
import json
import math
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile

MAC_CLI = '/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli'


def kicad_cli():
    for c in (os.environ.get('KICAD_CLI'), shutil.which('kicad-cli'), MAC_CLI):
        if c and os.path.exists(c):
            return c
    sys.exit('kicad-cli not found: set KICAD_CLI')


def drc_report(board):
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, 'drc.json')
        subprocess.run([kicad_cli(), 'pcb', 'drc', '--format', 'json', '--units', 'mm', '-o', out, board],
                       check=True, capture_output=True)
        with open(out) as f:
            return json.load(f)


def net_of(desc):
    m = re.search(r'\[([^\]]+)\]', desc or '')
    return m.group(1) if m else '?'


def leftovers(report, lengths=False):
    """[(x, y, net)] for every unconnected item, at the midpoint of its ends (mm); with `lengths`,
    [(x, y, net, airline mm)]."""
    rows = []
    for item in report.get('unconnected_items', []):
        ends = [i for i in item.get('items', []) if 'pos' in i]
        if not ends:
            continue
        x = sum(e['pos']['x'] for e in ends) / len(ends)
        y = sum(e['pos']['y'] for e in ends) / len(ends)
        row = (x, y, net_of(ends[0].get('description')))
        if lengths:
            row += (max((math.dist((a['pos']['x'], a['pos']['y']), (b['pos']['x'], b['pos']['y']))
                         for a in ends for b in ends), default=0.0),)
        rows.append(row)
    return rows


def bin_cells(rows, grid):
    cells = collections.defaultdict(list)
    for x, y, net, *_ in rows:
        cells[(int(x // grid) * grid, int(y // grid) * grid)].append(net)
    return sorted(cells.items(), key=lambda kv: (-len(kv[1]), kv[0]))


def cell_airlines(rows, grid):
    """{cell: median airline (mm)} for rows from leftovers(..., lengths=True)."""
    cells = collections.defaultdict(list)
    for x, y, _, length in rows:
        cells[(int(x // grid) * grid, int(y // grid) * grid)].append(length)
    return {c: statistics.median(v) for c, v in cells.items()}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('source', help='a .kicad_pcb board or a DRC .json report')
    ap.add_argument('--grid', type=float, default=10.0, help='cell size in mm (default 10)')
    ap.add_argument('--top', type=int, default=15, help='cells to print (default 15)')
    a = ap.parse_args(argv)
    if a.source.endswith('.json'):
        with open(a.source) as f:
            report = json.load(f)
    else:
        report = drc_report(a.source)
    rows = leftovers(report, lengths=True)
    cells = bin_cells(rows, a.grid)
    air = cell_airlines(rows, a.grid)
    print(f'{len(rows)} unconnected in {len(cells)} cells of {a.grid:g} mm (cell, count, median airline, nets)')
    for (x, y), nets in cells[:a.top]:
        note = '  (passing through)' if air[(x, y)] > 3 * a.grid else ''
        print(f'  ({x:g}, {y:g})  {len(nets):3d}  {air[(x, y)]:6.1f} mm  {", ".join(sorted(set(nets)))}{note}')
    return cells


if __name__ == '__main__':
    main()
