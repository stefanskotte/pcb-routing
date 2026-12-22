#!/usr/bin/env python3
"""Generate tools/placement.csv from fixed parts, a floorplan and a legaliser.

Run under KiCad's Python, which alone has pcbnew:
    /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/\
Current/bin/python3 tools/place.py [--variant NAME] [--seed N] [--sweeps N]
                                       [--output FILE] [--no-write]
                                       [--anchors JSON] [--data FILE]
                                       [--netlist XML]

Inputs:
  tools/placement_fixed.csv  parts fixed by earlier tasks, never moved
  tools/place_data.json      big anchors, groups, regions and escape rings;
                             see that file (--data replaces it, for try-outs)

Variants (owner 2026-12-11: "try with placing the smd networks first, then see
what can be moved topside after"): place_data.json's "variants" section holds
named overlays on the base data, chosen with --variant.  Variant A is the base
itself and writes tools/placement.csv; any other variant V writes
tools/placement_V.csv.  A variant may set "top_only" (SMD parts stay on the
front unless no front spot is in reach; see Placer.top_only) for single-sided
SMD assembly.

The placer is hierarchical:
  1. fixed parts and hand-floorplanned anchors go down first;
  2. big SMDs and through-hole parts follow, each at its nets' centroid or the
     nearest legal spot; every IC gets its decoupling caps as soon as it lands;
  3. everything else fills in by net centroid;
  4. simulated annealing nudges and swaps parts to shorten the nets, moving an
     IC together with its caps, and keeps every move legal.
If a decoupling cap finds no spot, the run restarts with a wider free ring
round the IC that crowded it out (a ring costs wire length, so only those ICs
get one).  A cap that still does not fit stops the run.

Legal means: courtyards (and pads) do not overlap per side, a back-side
courtyard does not cover a through-hole pad, the board edge, mounting holes and
Zorro pin fields are respected, and parts too tall for the accelerator keep-out
or a Zorro card stay out from under them.

Escape rings (place_data.json "spread", ref: margin mm) keep room round chosen
fine-pitch ICs for their fan-out tracks and vias: no other part may come within
the margin of the IC's courtyard, on either side of the board, apart from
decoupling caps and, on the far side, through-hole bodies (their pads still
count).  The rings hold during legalising and annealing alike.

The report's ratsnest_mm is the Manhattan spanning-tree length of every net
except the board-wide rails in POWER.
Heights match tests/test_pcb_place.py.
"""
import copy
import csv
import json
import math
import random
import re
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TOOLS = ROOT / "tools"
sys.path.insert(0, str(TOOLS))
import build_pcb  # noqa: E402

FIXED = TOOLS / "placement_fixed.csv"
DATA = TOOLS / "place_data.json"
OUTPUT = TOOLS / "placement.csv"
# The variant the repository board is built from (task 5R11 ruling 2; build_pcb.PLACEMENT_FILE).  The others are
# committed history: A, B and C predate the HDMI block in the netlist; A2 is A2H's base; AH is A's HDMI block.
DEFAULT_VARIANT = "A2H"
BOARD = 170.0
EDGE = 0.5                      # SMD courtyard to board edge
GRID = 0.25
KEEPOUT = (45.74, 33.01, 154.70, 142.05)
PAD_MARGIN = 0.35               # around a through-hole pad, for back-side parts
COURTYARD_GAP = 0.02
MAX_HALO_RETRIES = 10
DEFAULT_SEED = 6                # best of seeds 1-8 at 250 sweeps
DEFAULT_SWEEPS = 250
BACK_PENALTY = 15.0             # mm of wire a top-only part pays for sitting on the back (variants)
IC_HALO = 1.8                   # free ring kept round an IC while legalising, for its caps
DECOUPLE_RADIUS = 5.0
ZORRO = ("CN605", "CN604")
# Cards in the two slots, in plan: as tests/test_pcb_mech.py (pin rows centred
# at x 8.25 and 28.57, 2.5 mm solder side, 14 mm component side).
ZORRO_CARDS = ((4.95, 21.67, 23.05, 148.67), (25.27, 21.67, 43.37, 148.67))
HIGH_FOR_CARD = 7.5             # taller parts stay out from under a Zorro card
BIG_NET = 40                    # nets with more pins than this are not wire-length-scored
POWER = {"GND", "+5V", "+3V3", "+12V", "-12V", "-5V"}   # planes or wide pours: not scored
PLANE_NETS = {"GND", "+5V"}     # route.py's planes: their pads fan out to a via
BIG_BACK_MM2 = 100.0            # a back-side part this big leaves no via room through the board above it
HOLE_REFS = {"H1", "H2", "H3", "H4"}
DECOUPLE_VALUES = {"0.1uf", "100nf", "0.01uf", "0.22uf", "1uf"}
# Owner, 2026-12-11: "I would appreciate components not being around the ports and screw holes on the edges".
# Ruling: no courtyard (either side) within HOLE_CLEAR of a mounting hole's pad edge (standoff, screw head,
# screwdriver; route.py also keeps vias out of that ring); round each edge port no other part between it and the
# board edge, none in the gaps between neighbouring ports, and PORT_CLEAR free on the board side.
HOLE_CLEAR = 5.0
HOLE_PAD_RADIUS = 3.6           # MountingHole_Pad: 7.2 mm pad
PORT_CLEAR = 3.0
CORNER_REACH = 10.0             # a port this close to a second edge belongs to it too (ruling, fix round 1)
EDGE_PORTS = ("CN305", "CN200", "CN202", "CN205", "J1500", "CN1")   # Task 3 fixed rear and edge connectors
# Task 3 fixed parts inside a port band: they stay (ruling) and are reported.
KEEPOUT_EXCEPTIONS = {"J700", "CN304"}
ROTS = (0, 90, 180, 270)


class MissingCaps(Exception):
    """Some decoupling caps found no spot; `ics` are the ICs that crowded them out."""

    def __init__(self, caps, ics):
        super().__init__(f"decoupling caps unplaced: {caps}")
        self.ics = ics


# ---- model ---------------------------------------------------------------------

def rot_xy(lx, ly, rot):
    """A point of a footprint in board offsets, for a footprint at rot degrees."""
    c, s = {0: (1, 0), 90: (0, 1), 180: (-1, 0), 270: (0, -1)}[rot % 360]
    return lx * c + ly * s, -lx * s + ly * c


def local_to_board(lx, ly, rot, side):
    """Footprint-local offset to board offset, as build_pcb places it.

    build_pcb flips a part left-right first, which leaves the footprint with a
    stored orientation of 180, and then sets the orientation to rot: the pads
    of a back-side part end up mirrored in x and rotated by (rot - 180).
    """
    if side == "B":
        return rot_xy(-lx, ly, (rot - 180) % 360)
    return rot_xy(lx, ly, rot)


# KiCad's courtyard polygon lies the stroke less 5 um outside a straight outline's centre line (never inside it):
# measured on synthetic rectangles and segments of 5 to 150 um strokes (45 um for the library's 0.05 mm line;
# test_courtyard_boxes_are_exact holds it on every footprint in the design).  Its arcs and circles are polylines that
# stray up to KiCad's maximum arc error (ARC_HIGH_DEF, 5 um) either side of the true curve, so a curve grows by that
# much more and always contains KiCad's polygon (BT800: KiCad's bottom edge came out 42.6 or 47.6 um past the centre
# line, ours is 50 um).
STRAIGHT_LESS_NM = 5000
ARC_ERROR_NM = 5000


def _on_arc(t, a_s, a_m, a_e):
    """True if angle t lies on the arc from a_s through a_m to a_e (radians)."""
    two_pi = 2 * math.pi
    ccw = lambda a, b: (b - a) % two_pi
    if ccw(a_s, a_m) <= ccw(a_s, a_e):           # the arc runs counter-clockwise (increasing atan2)
        return ccw(a_s, t) <= ccw(a_s, a_e)
    return ccw(t, a_s) <= ccw(a_e, a_s)


def courtyard_box(fp, pcbnew, layer):
    """(x0, y0, x1, y1) mm of a footprint's courtyard on `layer`, None if it has none.

    Worked out from the courtyard shapes themselves, in whole nanometres.  Not from fp.GetCourtyard(): that polygon
    approximates arcs and circles by segments, and the approximation is not the same in every process (part 7:
    BT800's courtyard bottom came out 10.538857 or 10.54389 mm from one run to the next, which moved the caps near
    it and everything placed after them).  Straight outlines give exactly KiCad's box: the centre line plus the stroke less 5 um
    (measured for strokes of 5 to 150 um; the old rule, half the stroke + 20 um, agreed only at the library's
    0.05 mm and was 20 um out for 5R9's L1600, drawn at 0.01 mm).
    """
    pts = []
    for item in fp.GraphicalItems():
        if not isinstance(item, pcbnew.PCB_SHAPE) or item.GetLayer() != layer:
            continue
        kind = item.GetShape()
        straight = max(0, item.GetWidth() - STRAIGHT_LESS_NM)
        if kind == pcbnew.SHAPE_T_ARC or kind == pcbnew.SHAPE_T_CIRCLE:
            c, r = item.GetCenter(), item.GetRadius()
            g = straight + ARC_ERROR_NM
            if kind == pcbnew.SHAPE_T_CIRCLE:
                pts += [(c.x - r, c.y - r, g), (c.x + r, c.y + r, g)]
                continue
            ends = [item.GetStart(), item.GetArcMid(), item.GetEnd()]
            ang = [math.atan2(q.y - c.y, q.x - c.x) for q in ends]
            pts += [(q.x, q.y, g) for q in (ends[0], ends[2])]
            for t, dx, dy in ((0.0, r, 0), (math.pi / 2, 0, r), (math.pi, -r, 0), (-math.pi / 2, 0, -r)):
                if _on_arc(t, *ang):
                    pts.append((c.x + dx, c.y + dy, g))
        elif kind == pcbnew.SHAPE_T_POLY:
            poly = item.GetPolyShape()
            pts += [(poly.CVertex(i).x, poly.CVertex(i).y, straight) for i in range(poly.TotalVertices())]
        else:                                      # segment or rectangle: its two corners
            a, b = item.GetStart(), item.GetEnd()
            pts += [(a.x, a.y, straight), (b.x, b.y, straight)]
    if not pts:
        return None
    return (min(x - g for x, _, g in pts) / 1e6, min(y - g for _, y, g in pts) / 1e6,
            max(x + g for x, _, g in pts) / 1e6, max(y + g for _, y, g in pts) / 1e6)


class Footprint:
    """Courtyard box and pads, local to the anchor, read once per library part."""

    def __init__(self, fp, pcbnew, name):
        self.name = name
        self.pads = []
        self.through = []
        for pad in fp.Pads():
            p = pad.GetPosition()
            s = pad.GetSize(pcbnew.F_Cu)
            drill = pad.GetDrillSize().x / 1e6
            entry = (pad.GetNumber(), p.x / 1e6, p.y / 1e6, s.x / 1e6, s.y / 1e6,
                     drill, pad.HasHole())
            self.pads.append(entry)
            if pad.HasHole():
                self.through.append(entry)
        boxes = []
        for layer in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
            box = courtyard_box(fp, pcbnew, layer)
            if box:
                boxes.append(box)
                break
        if not boxes:      # the Zorro footprints: use their silkscreen box
            sil = [it.GetBoundingBox() for it in fp.GraphicalItems()
                   if isinstance(it, pcbnew.PCB_SHAPE)
                   and it.GetLayer() in (pcbnew.F_SilkS, pcbnew.F_Fab)]
            boxes.append((min(b.GetLeft() for b in sil) / 1e6,
                          min(b.GetTop() for b in sil) / 1e6,
                          max(b.GetRight() for b in sil) / 1e6,
                          max(b.GetBottom() for b in sil) / 1e6))
        x0, y0, x1, y1 = boxes[0]
        for entry in self.pads:      # some pads stick out past the courtyard
            hx, hy = entry[3] / 2, entry[4] / 2
            x0, y0 = min(x0, entry[1] - hx), min(y0, entry[2] - hy)
            x1, y1 = max(x1, entry[1] + hx), max(y1, entry[2] + hy)
        self.box = (x0, y0, x1, y1)
        self.is_tht = any(p[6] for p in self.pads)

    def box_at(self, rot, side):
        """Courtyard box offsets from the anchor for this rotation and side."""
        corners = []
        x0, y0, x1, y1 = self.box
        for lx, ly in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            corners.append(local_to_board(lx, ly, rot, side))
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        return (min(xs), min(ys), max(xs), max(ys))

    def pad_at(self, entry, rot, side):
        return local_to_board(entry[1], entry[2], rot, side)


class Part:
    __slots__ = ("ref", "fp", "value", "sheet", "dnp", "x", "y", "rot", "side",
                 "movable", "nets", "pinnet", "group", "rail", "tall", "cap_target",
                 "both_sides", "high")

    def __init__(self, ref, fp, info):
        self.ref = ref
        self.fp = fp
        self.value = info["value"]
        self.sheet = info["sheet"]
        self.dnp = info["dnp"]
        self.x = self.y = 0.0
        self.rot = 0
        self.side = "F"
        self.movable = True
        self.nets = set()
        self.pinnet = {}
        self.group = None
        self.rail = None
        self.tall = False
        self.high = False
        self.cap_target = None
        self.both_sides = not fp.is_tht


# ---- loading -------------------------------------------------------------------

def pin_key(ref_pin):
    """Stable order of (ref, pin): natural reference order, then natural pin order."""
    return build_pcb.natural_key(ref_pin[0]), build_pcb.natural_key(ref_pin[1])


def load_design(netlist=None):
    """(parts by ref, net -> [(ref, pin)], (ref, pin) -> (pintype, pinfunction)).

    Everything comes back in a canonical order (parts by natural reference, nets by name, each net's pins by
    natural reference and pin), never in the netlist file's order: the placer breaks ties by the order it meets
    parts, nets and pins in (relaxation sweeps, the annealer's part list, which supply pin a cap serves), so the
    file's order must not reach it.  `netlist`: a KiCad XML netlist to read instead of exporting one (tests).
    """
    import pcbnew
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(netlist) if netlist else Path(tmp) / "net.xml"
        if not netlist:
            proc = subprocess.run(
                [build_pcb.KICAD_CLI, "sch", "export", "netlist", "--format", "kicadxml",
                 "-o", str(out), str(build_pcb.SCHEMATIC)],
                capture_output=True, text=True)
            if proc.returncode != 0 or not out.exists():
                raise SystemExit(f"netlist export failed:\n{proc.stdout}\n{proc.stderr}")
        # nosemgrep: python.lang.security.use-defused-xml-parse.use-defused-xml-parse -- parses only the netlist kicad-cli just wrote locally; KiCad's Python has no defusedxml
        root = ET.parse(out).getroot()
    libs = build_pcb.footprint_libraries()
    cache = {}
    parts = {}
    for comp in root.find("components"):
        ref = comp.get("ref")
        if ref in HOLE_REFS:
            continue
        props = {p.get("name"): p.get("value") for p in comp.findall("property")}
        fpid = (comp.findtext("footprint") or "").strip()
        if fpid not in cache:
            nick, _, name = fpid.partition(":")
            fp = pcbnew.FootprintLoad(str(build_pcb.library_dir(nick, libs)), name)
            if fp is None:
                raise SystemExit(f"{ref}: footprint {fpid} not found")
            cache[fpid] = Footprint(fp, pcbnew, fpid)
        info = {"value": (comp.findtext("value") or "").strip(),
                "sheet": props.get("Sheetname", ""),
                "dnp": "dnp" in props}
        parts[ref] = Part(ref, cache[fpid], info)
    nets = {}
    meta = {}
    for net in root.find("nets"):
        name = net.get("name")
        pins = []
        for node in net:
            ref, pin = node.get("ref"), node.get("pin")
            meta[(ref, pin)] = (node.get("pintype") or "", node.get("pinfunction") or "")
            if ref in parts:
                pins.append((ref, pin))
                parts[ref].pinnet[pin] = name
        nets[name] = sorted(pins, key=pin_key)
    for part in parts.values():
        part.pinnet = dict(sorted(part.pinnet.items(), key=lambda kv: build_pcb.natural_key(kv[0])))
    parts = {ref: parts[ref] for ref in sorted(parts, key=build_pcb.natural_key)}
    nets = {name: nets[name] for name in sorted(nets)}
    return parts, nets, meta


def read_fixed():
    with open(FIXED, newline="", encoding="utf-8") as handle:
        return {r["ref"]: (float(r["x"]), float(r["y"]), int(float(r["rotation"])),
                           r["side"].strip().upper(), r["x"], r["y"], r["rotation"])
                for r in csv.DictReader(handle)}


# ---- occupancy -----------------------------------------------------------------

class Grid:
    """Rectangles per side, hashed by cell, for overlap queries."""

    CELL = 6.0

    def __init__(self):
        self.cells = [{}, {}]

    @staticmethod
    def layer(side):
        return 0 if side == "F" else 1

    def _keys(self, box):
        c = self.CELL
        for i in range(int(box[0] // c), int(box[2] // c) + 1):
            for j in range(int(box[1] // c), int(box[3] // c) + 1):
                yield (i, j)

    def add(self, box, side, tag):
        cells = self.cells[self.layer(side)]
        entry = (box, tag)
        for key in self._keys(box):
            cells.setdefault(key, []).append(entry)

    def remove_tag(self, box, side, tag):
        cells = self.cells[self.layer(side)]
        for key in self._keys(box):
            items = cells.get(key)
            if items:
                cells[key] = [e for e in items if e[1] != tag]

    def items_near(self, box, side):
        """(box, tag) entries in the cells `box` touches, each once."""
        cells = self.cells[self.layer(side)]
        seen = set()
        for key in self._keys(box):
            for entry in cells.get(key, ()):
                if id(entry) not in seen:
                    seen.add(id(entry))
                    yield entry

    def hit(self, box, side, ignore=None, gap=0.0, port=None):
        """The first tag whose box the given box (grown by `gap`) overlaps, None if none.  `port`: that port's own
        band ("keepout-PORT") does not count (its listed ESD part, see "port_parts"); the gaps between ports and the
        hole rings still do."""
        cells = self.cells[self.layer(side)]
        x0, y0, x1, y1 = box[0] - gap, box[1] - gap, box[2] + gap, box[3] + gap
        for key in self._keys(box):
            for b, tag in cells.get(key, ()):
                if port and tag == f"keepout-{port}":
                    continue
                if tag != ignore and x0 < b[2] and b[0] < x1 and y0 < b[3] and b[1] < y1:
                    return tag
        return None


def overlap(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def edge_keepouts(ports, holes, board=BOARD):
    """The port and screw-hole keep-outs: [(name, "box", (x0, y0, x1, y1)) or (name, "circle", (x, y, r))].

    `ports`: {ref: courtyard box} of the edge ports; `holes`: {ref: (x, y)} hole centres.  A port's band is its
    courtyard carried out to its nearest board edge and grown by PORT_CLEAR on the other three sides; a port within
    CORNER_REACH of a second edge belongs to that edge as well (a corner port: J1500 is on the top and the right
    edge).  The gap between two neighbouring ports on one edge is kept out from the edge to PORT_CLEAR past the
    shallower of them.
    """
    out = [(ref, "circle", (x, y, HOLE_PAD_RADIUS + HOLE_CLEAR)) for ref, (x, y) in sorted(holes.items())]
    by_edge = {}
    for ref, (x0, y0, x1, y1) in sorted(ports.items()):
        dist = {"top": y0, "bottom": board - y1, "left": x0, "right": board - x1}
        nearest = min((d, e) for e, d in dist.items())[1]
        c = PORT_CLEAR
        for edge in sorted(e for e, d in dist.items() if e == nearest or d <= CORNER_REACH):
            band = {"top": (x0 - c, -10.0, x1 + c, y1 + c), "bottom": (x0 - c, y0 - c, x1 + c, board + 10.0),
                    "left": (-10.0, y0 - c, x1 + c, y1 + c), "right": (x0 - c, y0 - c, board + 10.0, y1 + c)}[edge]
            out.append((ref, "box", band))
            by_edge.setdefault(edge, []).append((ref, (x0, y0, x1, y1)))
    for edge, items in sorted(by_edge.items()):
        along = 0 if edge in ("top", "bottom") else 1
        items.sort(key=lambda it: it[1][along])
        for (ra, a), (rb, b) in zip(items, items[1:]):
            lo, hi = a[along + 2], b[along]
            if hi <= lo:
                continue
            c = PORT_CLEAR
            gap = {"top": (lo, -10.0, hi, min(a[3], b[3]) + c), "bottom": (lo, max(a[1], b[1]) - c, hi, board + 10),
                   "left": (-10.0, lo, min(a[2], b[2]) + c, hi), "right": (max(a[0], b[0]) - c, lo, board + 10, hi)}
            out.append((f"{ra}-{rb}", "box", gap[edge]))
    return out


def keepout_hits(box, keepouts):
    """Names of the keep-outs a courtyard box enters."""
    hits = []
    for name, kind, g in keepouts:
        if kind == "box":
            if overlap(box, g):
                hits.append(name)
        else:
            dx = max(box[0] - g[0], 0.0, g[0] - box[2])
            dy = max(box[1] - g[1], 0.0, g[1] - box[3])
            if math.hypot(dx, dy) < g[2]:
                hits.append(name)
    return hits


def keepout_boxes(keepouts, strips=12):
    """The keep-outs as boxes for the placer's grid: a circle as a stack of strips that covers it."""
    out = []
    for name, kind, g in keepouts:
        if kind == "box":
            out.append((name, g))
            continue
        x, y, r = g
        h = 2 * r / strips
        for k in range(strips):
            ya, yb = y - r + k * h, y - r + (k + 1) * h
            near = min(abs(ya - y), abs(yb - y)) if not ya <= y <= yb else 0.0
            w = math.sqrt(max(r * r - near * near, 0.0))
            out.append((name, (x - w, ya, x + w, yb)))
    return out


# ---- placer --------------------------------------------------------------------

LOCAL_LIFT_MAX_AREA = 25.0     # mm2 of courtyard: local placement lifts only small parts out of its window


class Placer:
    def __init__(self, parts, nets, meta, data, fixed, rng):
        self.parts = parts
        self.nets = nets
        self.meta = meta
        self.data = data
        self.fixed = fixed
        self.rng = rng
        self.grid = Grid()
        self.pad_grid = Grid()
        self.scored = {}           # net -> pin list, nets used for wire length
        self.caps_of = {}          # IC ref -> decoupling caps tied to its pins
        self.halo = 0.0            # extra courtyard gap, only while legalising an IC
        self.halo_ics = {}         # IC ref -> that gap in mm; see main()
        self.unserved = set()      # ICs that could not get a cap next to them
        self.rings = dict(data.get("spread", {}))   # IC ref -> escape ring margin, mm
        self.ring_grid = Grid()    # the rings, on both sides, tagged by IC ref
        self.clear = dict(data.get("clear", {}))   # ref -> front-side clearance, mm (connector housings, fingers)
        self.clear_grid = Grid()   # those clearances, front side, tagged by ref
        self.top = data.get("top_only")
        # a port's own ESD part may stand in that port's keep-out (owner 2026-12-11: "3 mm clear round a port's
        # courtyard on the board side, with the port's own ESD or filter parts as listed exceptions")
        self.port_parts = dict((data.get("local") or {}).get("port_parts", {}))
        self.via_room = float(data.get("via_room", 0.0))
        self.via_parts = set()     # parts whose plane pad fans out to a via: see needs_via_room
        if self.via_room:
            for part in self.parts.values():
                if self.needs_via_room(part):
                    self.via_parts.add(part.ref)
                    self.clear[part.ref] = max(self.clear.get(part.ref, 0.0), self.via_room)
        self.decap_refs = set()    # filled in run(): parts allowed inside a ring
        # state of the placing in progress (5R10 review M1: declared here, not set ad hoc)
        self.skip_rings = False    # legal() leaves the escape rings out (run_local, a base part kept in place)
        self.decap_for = None      # the IC whose decap find_decap_spot is placing, if any
        self.decap_under_ic = False   # find_decap_spot tries the IC's other side first (local mode)
        self.pins_taken = {}       # (IC ref, supply pin) -> caps already serving it
        self.setup_nets()
        self.setup_tall()
        self.setup_obstacles()
        self.groups = {}
        self.setup_groups()

    # ---- static set-up -----------------------------------------------------
    def setup_nets(self):
        for name, pins in self.nets.items():
            if name in POWER or len(pins) < 2 or len(pins) > BIG_NET:
                continue
            self.scored[name] = pins
            for ref, _ in pins:
                self.parts[ref].nets.add(name)
        for part in self.parts.values():      # sets would make runs irreproducible
            part.nets = sorted(part.nets)

    def setup_tall(self):
        for part in self.parts.values():
            name = part.fp.name
            if re.search(r"PinHeader|PinSocket|FanHeader|DSUB|USB_A|Jack_|Molex", name):
                part.tall = True
            m = re.search(r"CP_Elec_([\d.]+)x([\d.]+)", name)
            if m and float(m.group(2)) + 0.5 > 10.0:
                part.tall = True
            if part.ref == "HY200":
                part.tall = True
            if "CP_Elec" in name:
                part.both_sides = False     # electrolytics stay on the front
                if m and float(m.group(2)) + 0.5 > HIGH_FOR_CARD:
                    part.high = True
            if re.search(r"Package_DIP|DIP-\d+_W", name) and "Oscillator" not in name:
                part.high = True            # 9 mm sockets do not fit under a card
            if "PLCC" in name and (part.fp.is_tht or "Socket" in name):
                part.high = True            # a PLCC socket (Agnus) is 9 mm; a soldered PLCC (the flashes) about 4 mm
            part.high = part.high or part.tall
            if part.ref.startswith("BT"):
                part.both_sides = False

    def setup_obstacles(self):
        for hole, (x, y) in build_pcb.MOUNTING_HOLES.items():
            box = (x - 4.1, y - 4.1, x + 4.1, y + 4.1)
            self.grid.add(box, "F", hole)
            self.grid.add(box, "B", hole)

    def add_zorro_fields(self, parts):
        """Keep other parts' pads off the 2x50 pin fields on the back side."""
        for ref in ZORRO:
            xs, ys = [], []
            part = parts[ref]
            for entry in part.fp.pads:
                dx, dy = part.fp.pad_at(entry, part.rot, part.side)
                xs.append(part.x + dx)
                ys.append(part.y + dy)
            margin = 1.2
            box = (min(xs) - margin, min(ys) - margin, max(xs) + margin, max(ys) + margin)
            self.grid.add(box, "B", f"field-{ref}")

    def setup_groups(self):
        for group in self.data["groups"]:
            self.groups[group["name"]] = group
        for part in self.parts.values():
            part.group = self.group_of(part)

    def group_of(self, part):
        for group in self.data["groups"]:
            if part.ref in group.get("refs", ()):
                return group
        for group in self.data["groups"]:
            if part.sheet in group.get("sheets", ()):
                return group
        return None

    # ---- geometry ----------------------------------------------------------
    def box_of(self, part, x=None, y=None, rot=None, side=None):
        x = part.x if x is None else x
        y = part.y if y is None else y
        rot = part.rot if rot is None else rot
        side = part.side if side is None else side
        b = part.fp.box_at(rot, side)
        return (x + b[0], y + b[1], x + b[2], y + b[3])

    def pads_abs(self, part):
        result = {}
        for entry in part.fp.pads:
            dx, dy = part.fp.pad_at(entry, part.rot, part.side)
            result.setdefault(entry[0], (part.x + dx, part.y + dy))
        return result

    def through_boxes(self, part, x, y, rot, side):
        out = []
        for entry in part.fp.through:
            dx, dy = part.fp.pad_at(entry, rot, side)
            r = max(entry[3], entry[4]) / 2 + PAD_MARGIN
            cx, cy = x + dx, y + dy
            out.append((cx - r, cy - r, cx + r, cy + r))
        return out

    def ring_box(self, part, x=None, y=None, rot=None, side=None):
        margin = self.rings[part.ref]
        b = self.box_of(part, x, y, rot, side)
        return (b[0] - margin, b[1] - margin, b[2] + margin, b[3] + margin)

    def ring_clear(self, part, x, y, rot, side):
        """True if `part` respects every escape ring, and its own ring is free."""
        if part.ref in self.decap_refs:
            return True
        box = self.box_of(part, x, y, rot, side)
        if self.ring_grid.hit(box, side, part.ref):
            return False
        if part.ref not in self.rings:
            return True
        ring = self.ring_box(part, x, y, rot, side)
        far = "B" if side == "F" else "F"
        for s in (side, far):
            for b, tag in self.grid.items_near(ring, s):
                if tag == part.ref or tag in self.decap_refs or not overlap(ring, b):
                    continue
                other = self.parts.get(tag)
                if s == far and other is not None and other.fp.is_tht:
                    continue           # a through-hole body: its pads are checked below
                return False
        return not self.pad_grid.hit(ring, "B", part.ref)

    def clear_box(self, part, x=None, y=None, rot=None, side=None):
        margin = self.clear[part.ref]
        b = self.box_of(part, x, y, rot, side)
        return (b[0] - margin, b[1] - margin, b[2] + margin, b[3] + margin)

    def front_clear(self, part, x, y, rot, side, ignore=None):
        """True if `part` keeps out of every front clearance ("clear"), and its own clearance holds no front part.

        A clearance is free room on the front round a connector or jumper: a mated cable housing, a finger.  Keep-outs,
        holes and the Zorro pin fields may lie inside it (nothing stands there anyway).
        """
        if side != "F":
            return True
        box = self.box_of(part, x, y, rot, side)
        if self.clear_grid.hit(box, "F", part.ref):
            return False
        if part.ref not in self.clear:
            return True
        ring = self.clear_box(part, x, y, rot, side)
        for b, tag in self.grid.items_near(ring, "F"):
            if tag in (part.ref, ignore) or tag.startswith(("keepout-", "field-")) or tag in HOLE_REFS:
                continue
            if overlap(ring, b):
                return False
        return True

    def over_big_back_part(self, box):
        """True if `box` lies over a big part on the back (BIG_BACK_MM2 or more of courtyard), whose copper leaves no
        room for a through via (fix round 2 of part 7: C420's GND pad sat over BT800 and could not fan out)."""
        for b, tag in self.grid.items_near(box, "B"):
            other = self.parts.get(tag)
            if other is not None and overlap(box, b) and self.box_area(other) >= BIG_BACK_MM2:
                return True
        return False

    def legal(self, part, x, y, rot, side, ignore=None):
        box = self.box_of(part, x, y, rot, side)
        # board
        margin = 0.0 if part.fp.is_tht else EDGE
        if box[0] < margin or box[1] < margin or box[2] > BOARD - margin or box[3] > BOARD - margin:
            return False
        if part.tall and overlap(box, KEEPOUT):
            return False
        if part.high and any(overlap(box, card) for card in ZORRO_CARDS):
            return False
        if not part.both_sides and side == "B":
            return False
        if self.grid.hit(box, side, ignore, COURTYARD_GAP + self.halo, port=self.port_parts.get(part.ref)):
            return False
        if side == "B":
            if self.pad_grid.hit(box, "B", ignore, self.halo):
                return False
        if part.fp.through:
            for pbox in self.through_boxes(part, x, y, rot, side):
                if self.grid.hit(pbox, "B", ignore):
                    return False
                if self.ring_grid.hit(pbox, "B", part.ref):
                    return False
        if not self.front_clear(part, x, y, rot, side, ignore):
            return False
        if side == "F" and part.ref in self.via_parts and self.over_big_back_part(box):
            return False
        return self.skip_rings or self.ring_clear(part, x, y, rot, side)

    def put(self, part, x, y, rot, side):
        part.x, part.y, part.rot, part.side = x, y, rot, side
        self.grid.add(self.box_of(part), side, part.ref)
        for pbox in self.through_boxes(part, x, y, rot, side):
            self.pad_grid.add(pbox, "B", part.ref)
        if part.ref in self.rings:
            for s in ("F", "B"):
                self.ring_grid.add(self.ring_box(part), s, part.ref)
        if part.ref in self.clear and side == "F":
            self.clear_grid.add(self.clear_box(part), "F", part.ref)

    def lift(self, part):
        self.grid.remove_tag(self.box_of(part), part.side, part.ref)
        for pbox in self.through_boxes(part, part.x, part.y, part.rot, part.side):
            self.pad_grid.remove_tag(pbox, "B", part.ref)
        if part.ref in self.rings:
            for s in ("F", "B"):
                self.ring_grid.remove_tag(self.ring_box(part), s, part.ref)
        if part.ref in self.clear and part.side == "F":
            self.clear_grid.remove_tag(self.clear_box(part), "F", part.ref)

    # ---- targets -----------------------------------------------------------
    def net_points(self, part, placed):
        pts = []
        for net in part.nets:
            pins = self.scored[net]
            weight = 1.0 / max(1, len(pins) - 1)
            for ref, _ in pins:
                other = self.parts[ref]
                if ref != part.ref and ref in placed:
                    pts.append((other.x, other.y, weight))
        return pts

    def target(self, part, placed):
        pts = self.net_points(part, placed)
        group = part.group
        cx, cy = group["center"] if group else (85.0, 85.0)
        if not pts:
            return cx, cy
        total = sum(p[2] for p in pts)
        x = sum(p[0] * p[2] for p in pts) / total
        y = sum(p[1] * p[2] for p in pts) / total
        return x, y

    def snap(self, v):
        return round(v / GRID) * GRID

    def group_region(self, part):
        if part.group and part.group.get("region"):
            return part.group["region"]
        return None

    def needs_via_room(self, part):
        """A two-pad SMD part with a pad on a plane net: its fan-out via has to find room beside it.

        Fix round 2 of part 7: packed on the front among other passives, R305's GND pad had no via spot and route.py
        stopped (then C420's, an electrolytic).  "via_room" (mm, a variant option for the top-side variants) keeps that
        much free on the front round such a part ("clear"; it applies on the front only).
        """
        if part.fp.is_tht or len({e[0] for e in part.fp.pads}) != 2:
            return False
        return any(net in PLANE_NETS for net in part.pinnet.values())

    def top_only(self, part):
        """True if this variant keeps `part` on the front (single-sided SMD assembly).

        Such a part goes on the back only where no front spot is in reach (place_free, find_decap_spot), and
        annealing charges it BACK_PENALTY mm of wire while it stays there.
        """
        if not self.top or not part.both_sides:
            return False
        if self.top.get("except_decaps") and self.is_decap(part):
            return False
        return not any(re.fullmatch(pat, part.ref) for pat in self.top.get("except_refs", ()))

    def side_cost(self, part, side=None):
        side = part.side if side is None else side
        return BACK_PENALTY if side == "B" and self.top_only(part) else 0.0

    def side_order(self, part, x, y):
        order = []
        pref = None
        if part.group:
            pref = part.group.get("side")
        if part.ref in self.data.get("sides", {}):
            pref = self.data["sides"][part.ref]
        if not part.both_sides:
            return ["F"]
        if pref == "B":
            order = ["B", "F"]
        elif pref == "F":
            order = ["F", "B"]
        else:
            order = ["F", "B"]
        return order

    def find_spot(self, part, tx, ty, placed, region=None, max_radius=60.0, sides=None):
        """Nearest legal grid spot, scanning square rings out from (tx, ty); `sides` limits the sides tried."""
        tx, ty = self.snap(tx), self.snap(ty)
        step = GRID
        rots = self.rotations(part)
        sides = sides or self.side_order(part, tx, ty)
        r = 0.0
        best = None
        while r <= max_radius:
            pts = []
            n = max(1, int(r / step)) if r > 0 else 0
            if r == 0:
                pts = [(tx, ty)]
            else:
                for i in range(-n, n + 1):
                    d = i * step
                    pts.extend([(tx + d, ty - r), (tx + d, ty + r),
                                (tx - r, ty + d), (tx + r, ty + d)])
            for x, y in pts:
                if region and not (region[0] <= x <= region[2] and region[1] <= y <= region[3]):
                    continue
                for side in sides:
                    for rot in rots:
                        if self.legal(part, x, y, rot, side):
                            cost = self.place_cost(part, x, y, rot, side, placed)
                            if best is None or cost < best[0]:
                                best = (cost, x, y, rot, side)
            if best is not None and r > 0:
                return best
            r += step * (1 if r < 4 else 2)
        return best

    def rotations(self, part):
        name = part.fp.name
        if re.search(r"R_0|C_0|L_0|D_SOD|Fuse|C_1206|R_1206|C_1|R_0805|Feedthrough", name):
            return (0, 90)
        return ROTS

    def place_cost(self, part, x, y, rot, side, placed):
        old = (part.x, part.y, part.rot, part.side)
        part.x, part.y, part.rot, part.side = x, y, rot, side
        cost = self.part_wire(part, placed)
        part.x, part.y, part.rot, part.side = old
        return cost

    def part_wire(self, part, placed=None):
        """HPWL of the nets on this part, using pad positions of placed parts."""
        total = 0.0
        for net in part.nets:
            total += self.net_hpwl(net, placed)
        return total

    def pin_pos(self, ref, pin):
        part = self.parts[ref]
        pads = self.pad_cache.get(ref)
        if pads is None:
            pads = self.pads_abs(part)
        return pads.get(pin, (part.x, part.y))

    def net_hpwl(self, net, placed):
        xmin = ymin = 1e9
        xmax = ymax = -1e9
        count = 0
        for ref, pin in self.scored[net]:
            if placed is not None and ref not in placed:
                continue
            x, y = self.pin_pos(ref, pin)
            xmin, xmax = min(xmin, x), max(xmax, x)
            ymin, ymax = min(ymin, y), max(ymax, y)
            count += 1
        if count < 2:
            return 0.0
        return xmax - xmin + ymax - ymin

    # ---- pipeline ----------------------------------------------------------
    def run(self):
        self.pad_cache = {}
        self.decap_refs = {p.ref for p in self.parts.values() if self.is_decap(p)}
        unknown = sorted(set(self.rings) - set(self.parts))
        if unknown:
            raise SystemExit(f"spread names parts not in the design: {unknown}")
        unknown = sorted(set(self.clear) - set(self.parts))
        if unknown:
            raise SystemExit(f"clear names parts not in the design: {unknown}")
        placed = set()
        for ref, value in self.fixed.items():
            part = self.parts[ref]
            part.movable = False
            self.put(part, value[0], value[1], value[2], value[3])
            placed.add(ref)
        self.add_zorro_fields(self.parts)
        self.keepouts = edge_keepouts({ref: self.box_of(self.parts[ref]) for ref in EDGE_PORTS},
                                      build_pcb.MOUNTING_HOLES)
        for name, box in keepout_boxes(self.keepouts):
            for side in ("F", "B"):
                self.grid.add(box, side, f"keepout-{name}")
        for ref, (x, y, rot, side) in self.data["anchors"].items():
            part = self.parts[ref]
            if ref in placed:
                raise SystemExit(f"{ref} is fixed and anchored")
            part.movable = False
            if not self.legal(part, x, y, rot, side):
                hit = self.grid.hit(self.box_of(part, x, y, rot, side), side, None, COURTYARD_GAP)
                raise SystemExit(f"anchor {ref} is illegal at {x},{y} (hits {hit})")
            self.put(part, x, y, rot, side)
            placed.add(ref)
        for part in self.parts.values():
            if part.ref in placed:
                self.pad_cache[part.ref] = self.pads_abs(part)
        self.relax(placed)
        free = [p for p in self.parts.values() if p.ref not in placed]
        # Big or through-hole first: they are the hard ones to fit.
        def rank(p):
            region_ic = bool(self.group_region(p)) and not p.fp.is_tht \
                and self.box_area(p) >= 25.0
            return (not region_ic, not p.fp.is_tht, -self.box_area(p), p.ref)
        order = sorted(free, key=rank)
        hard = [p for p in order if p.fp.is_tht or self.box_area(p) >= 25.0
                or "CP_Elec" in p.fp.name]
        self.pins_taken = {}
        self.cap_pool = [p for p in free if self.is_decap(p)]
        # Big fixed chips get their caps first, then each free IC as it lands.
        for ref in sorted(placed, key=build_pcb.natural_key):
            self.serve_ic(self.parts[ref], placed)
        supply_ics = {r for rail in sorted({self.rail_of(c) for c in self.cap_pool})
                      for r, _ in self.supply_pins(rail)}
        order_rest = [p for p in free if p not in hard and p.ref in supply_ics]
        for part in hard + order_rest:
            if self.is_decap(part) or part.ref in placed:
                continue
            self.halo = self.halo_ics.get(part.ref, 0.0)
            self.place_free(part, placed)
            self.halo = 0.0
            self.serve_ic(part, placed)
        decaps = [p for p in self.cap_pool if p.ref not in placed]
        self.place_decaps(decaps, placed)
        lonely = sorted(r for r in self.unserved if r not in self.caps_of)
        if lonely:
            raise MissingCaps(lonely, set(lonely))
        rest = [p for p in free if p.ref not in placed]
        rest.sort(key=lambda p: (-len(p.nets), p.ref))
        for part in rest:
            self.place_free(part, placed)
        for part in self.parts.values():
            self.pad_cache[part.ref] = self.pads_abs(part)
        return placed

    # ---- local placement (task 5R10) ---------------------------------------------
    def run_local(self, base, local, changed=()):
        """Keep a proven placement and place only what is new.  `base`: {ref: (x, y, rot, side)} from a committed
        placement CSV; `local`: the variant's "local" data:
        - "window" [x0, y0, x1, y1]: base parts centred in it, smaller than LOCAL_LIFT_MAX_AREA and not decoupling
          caps (an existing IC keeps its own), are lifted (the
          block's room), then put back at the nearest legal spot to where they were, once the new parts are in;
          bigger parts (the chip RAM beside it, say) keep their spot;
        - "sheets": the sheets whose new parts go inside the window (others go where their nets pull them);
        - "lift": more boxes whose small parts are lifted the same way (room for a part outside the window);
        - "near": {ref regex: {"to": REF, "net": NET or null, "in_window": bool, "region": box} or {"at": [x, y],
          ...}}: a new part's target is that part's pin on NET (or the pin they share a net on, or its centre), or
          the point given, instead of its nets' centroid; "region" limits where it may go.
        Parts in `changed` (a new footprint under an old ref) keep their spot and go in first; anchored parts are
        never lifted.  Every base part not lifted keeps its spot; any that is no longer legal is moved like a lifted
        one.  No annealing: what does not move stays exactly where routing proved it.  Returns
        {"lifted": [refs], "moved": {ref: [old, new]}, "new": [refs]}."""
        self.pad_cache = {}
        self.decap_refs = {p.ref for p in self.parts.values() if self.is_decap(p)}
        placed = set()
        for ref, value in self.fixed.items():
            part = self.parts[ref]
            part.movable = False
            self.put(part, value[0], value[1], value[2], value[3])
            placed.add(ref)
        self.add_zorro_fields(self.parts)
        self.keepouts = edge_keepouts({ref: self.box_of(self.parts[ref], *base[ref])
                                       if ref in base and ref not in self.fixed else self.box_of(self.parts[ref])
                                       for ref in EDGE_PORTS}, build_pcb.MOUNTING_HOLES)
        for name, box in keepout_boxes(self.keepouts):
            for side in ("F", "B"):
                self.grid.add(box, side, f"keepout-{name}")
        window = tuple(local["window"])
        lift_boxes = [window] + [tuple(b) for b in local.get("lift", ())]
        anchors = set(self.data.get("anchors", {}))
        lifted, moved = [], {}
        order = sorted((r for r in base if r in self.parts and r not in placed),
                       key=lambda r: (r not in changed, build_pcb.natural_key(r)))
        for ref in order:
            part = self.parts[ref]
            x, y, rot, side = base[ref]
            if (ref not in anchors and ref not in changed and self.box_area(part) < LOCAL_LIFT_MAX_AREA
                    and not self.is_decap(part)                 # an existing IC keeps its decoupling
                    and any(b[0] <= x <= b[2] and b[1] <= y <= b[3] for b in lift_boxes)):
                lifted.append(part)
                continue
            # the base passed every rule as a whole; escape rings are checked one way only (a part put after a
            # ring is refused where one put before it is not), so a kept part is checked without them: what can
            # have changed is the courtyards and keep-outs (a new footprint, a new port band)
            self.skip_rings = True
            try:
                ok = self.legal(part, x, y, rot, side)
            finally:
                self.skip_rings = False
            if ok:
                self.put(part, x, y, rot, side)
                placed.add(ref)
            else:
                if ref in changed:
                    raise SystemExit(f"{ref}: its new footprint does not fit its old spot")
                lifted.append(part)
        for ref in placed:
            self.pad_cache[ref] = self.pads_abs(self.parts[ref])
        new = sorted((p for p in self.parts.values() if p.ref not in base and p.ref not in placed),
                     key=lambda p: build_pcb.natural_key(p.ref))
        self.pins_taken = {}
        self.cap_pool = [p for p in new if self.is_decap(p)]
        others = [p for p in new if not self.is_decap(p)]
        others.sort(key=lambda p: (not p.fp.is_tht and self.box_area(p) < 25.0, -self.box_area(p),
                                   build_pcb.natural_key(p.ref)))
        def follows(q):                # the part q's "near" spec points at, if any
            for pattern, spec in sorted(local.get("near", {}).items()):
                if re.fullmatch(pattern, q.ref):
                    return spec.get("to")
            return None

        def put_new(part):
            tx, ty, region = self.local_target(part, local, placed, window)
            spot = self.find_spot(part, tx, ty, placed, region, max_radius=40.0)
            if spot is None:
                print(f"warning: {part.ref} found no spot within 40 mm of its target; placed further off",
                      file=sys.stderr)
                spot = self.find_spot(part, tx, ty, placed, None, max_radius=170.0)
            if spot is None:
                raise SystemExit(f"no legal spot for {part.ref} ({part.fp.name})")
            _, nx, ny, rot, side = spot
            self.put(part, nx, ny, rot, side)
            self.pad_cache[part.ref] = self.pads_abs(part)
            placed.add(part.ref)
        # a new IC's decaps go under it on the other side first (local mode: as close to the pin as can be)
        self.decap_under_ic = True
        for part in others:
            if part.ref in placed:
                continue
            put_new(part)
            # the parts that must sit by this one's pins (HSTX resistors, the regulator's inductor) go next, before
            # its decaps take the room round it
            for q in others:
                if q.ref not in placed and follows(q) == part.ref:
                    put_new(q)
            self.serve_ic(part, placed)
        self.place_decaps([p for p in self.cap_pool if p.ref not in placed], placed)
        self.decap_under_ic = False
        for part in sorted(lifted, key=lambda p: (-self.box_area(p), build_pcb.natural_key(p.ref))):
            x, y, rot, side = base[part.ref]
            spot = None
            if self.is_decap(part):
                # a lifted decoupling cap goes back next to the supply pin nearest where it was
                pins = [(math.hypot(px - x, py - y), ref, pin) for ref, pin in self.supply_pins(self.rail_of(part))
                        if ref in placed for px, py in [self.pin_pos(ref, pin)]]
                for _, ref, pin in sorted(pins)[:3]:
                    self.decap_for = ref
                    spot = self.find_decap_spot(part, *self.pin_pos(ref, pin), placed)
                    self.decap_for = None
                    if spot is not None:
                        break
            if spot is None:
                spot = self.find_spot(part, x, y, placed, None, max_radius=40.0,
                                      sides=[side, "FB".replace(side, "")])
            if spot is None:
                spot = self.find_spot(part, x, y, placed, None, max_radius=170.0)
            if spot is None:
                raise SystemExit(f"no legal spot for displaced {part.ref}")
            _, nx, ny, nrot, nside = spot
            self.put(part, nx, ny, nrot, nside)
            self.pad_cache[part.ref] = self.pads_abs(part)
            placed.add(part.ref)
            if (nx, ny, nrot, nside) != (x, y, rot, side):
                moved[part.ref] = [[x, y, rot, side], [nx, ny, nrot, nside]]
        for part in self.parts.values():
            self.pad_cache[part.ref] = self.pads_abs(part)
        return {"lifted": sorted((p.ref for p in lifted), key=build_pcb.natural_key), "moved": moved,
                "new": [p.ref for p in new]}

    def local_target(self, part, local, placed, window):
        """(x, y, region) for a new part in local placement (see run_local)."""
        in_window = part.sheet in local.get("sheets", ())
        tx, ty = self.target(part, placed)
        for pattern, spec in sorted(local.get("near", {}).items()):
            if not re.fullmatch(pattern, part.ref):
                continue
            if "at" in spec:
                tx, ty = spec["at"]
            else:
                other = self.parts[spec["to"]]
                pins = [pin for pin, net in other.pinnet.items()
                        if (spec.get("net") and net == spec["net"]) or (not spec.get("net") and net in part.nets)]
                tx, ty = self.pin_pos(other.ref, pins[0]) if pins else (other.x, other.y)
            if spec.get("region"):
                return tx, ty, tuple(spec["region"])
            in_window = spec.get("in_window", in_window)
            break
        if in_window:
            tx = min(max(tx, window[0]), window[2])
            ty = min(max(ty, window[1]), window[3])
            return tx, ty, window
        return tx, ty, None

    def box_area(self, part):
        b = part.fp.box
        return (b[2] - b[0]) * (b[3] - b[1])

    def is_decap(self, part):
        return bool(self.rail_of(part))

    def rail_of(self, part):
        if part.rail is not None:
            return part.rail or None
        rail = None
        if re.fullmatch(r"C\d+|CX\d|C\d+[A-Z]", part.ref) and "CP_Elec" not in part.fp.name \
                and part.value.lower() in DECOUPLE_VALUES:
            nets = [part.pinnet.get("1"), part.pinnet.get("2")]
            if "GND" in nets and len(set(nets)) == 2:
                other = nets[0] if nets[1] == "GND" else nets[1]
                if other and self.supply_pins(other):
                    rail = other
        part.rail = rail or ""
        return rail

    def supply_pins(self, rail):
        out = []
        for ref, pin in self.nets.get(rail, ()):
            if not re.match(r"(U|X\d|HY)", ref) or ref.startswith("XC"):
                continue
            kind, func = self.meta.get((ref, pin), ("", ""))
            if kind.startswith("power_in") or re.search(r"VCC|VDD|\bV\+\B", func.upper()):
                if not self.parts[ref].dnp:
                    out.append((ref, pin))
        return out

    def relax(self, placed):
        """Rough positions for free parts: net centroid with group attraction."""
        pos = {}
        for p in self.parts.values():
            if p.ref in placed:
                continue
            g = p.group
            pos[p.ref] = tuple(g["center"]) if g else (85.0, 85.0)
        weight_group = 0.15
        for _ in range(35):
            for ref, (ox, oy) in pos.items():
                part = self.parts[ref]
                sx = sy = sw = 0.0
                for net in part.nets:
                    pins = self.scored[net]
                    w = 1.0 / max(1, len(pins) - 1)
                    for r, pin in pins:
                        if r == ref:
                            continue
                        if r in pos:
                            qx, qy = pos[r]
                        else:
                            qx, qy = self.pin_pos(r, pin)
                        sx += qx * w
                        sy += qy * w
                        sw += w
                g = part.group
                cx, cy = g["center"] if g else (85.0, 85.0)
                sx += cx * weight_group * max(1.0, sw)
                sy += cy * weight_group * max(1.0, sw)
                sw += weight_group * max(1.0, sw)
                if sw > 0:
                    x = sx / sw
                    y = sy / sw
                    pos[ref] = (x, y)
        for ref, (x, y) in pos.items():
            part = self.parts[ref]
            region = self.group_region(part)
            if region:
                x = min(max(x, region[0]), region[2])
                y = min(max(y, region[1]), region[3])
            part.x, part.y = x, y

    def place_free(self, part, placed):
        region = self.group_region(part)
        tx, ty = part.x, part.y
        spot = None
        # A top-only part looks for a front spot first, and takes the back only where the front has none in reach.
        for sides in ((["F"], None) if self.top_only(part) else (None,)):
            spot = self.find_spot(part, tx, ty, placed, region, max_radius=30.0, sides=sides)
            if spot is None and region:
                spot = self.find_spot(part, tx, ty, placed, None, max_radius=40.0, sides=sides)
            if spot is not None:
                break
        if spot is not None and region and not (region[0] <= spot[1] <= region[2]
                                                and region[1] <= spot[2] <= region[3]):
            print(f"warning: {part.ref} did not fit its region {region}", file=sys.stderr)
        if spot is None:
            spot = self.find_spot(part, tx, ty, placed, None, max_radius=170.0)
        if spot is None:
            raise SystemExit(f"no legal spot for {part.ref} ({part.fp.name})")
        _, x, y, rot, side = spot
        self.put(part, x, y, rot, side)
        self.pad_cache[part.ref] = self.pads_abs(part)
        placed.add(part.ref)

    def serve_ic(self, ic, placed):
        """Reserve decoupling caps next to a just-placed IC's supply pins."""
        pins = {}
        for rail in sorted({self.rail_of(c) for c in self.cap_pool}):
            for ref, pin in self.supply_pins(rail):
                if ref == ic.ref:
                    pins.setdefault(rail, []).append(pin)
        # Rails with the fewest ICs first: their caps have the fewest places to go.
        for rail, plist in sorted(pins.items(), key=lambda kv: (
                len({r for r, _ in self.supply_pins(kv[0])}), kv[0])):
            pool = [c for c in self.cap_pool if self.rail_of(c) == rail and c.ref not in placed]
            pool.sort(key=lambda c: (c.sheet != ic.sheet, c.ref))
            want = len(plist)
            if len({r for r, _ in self.supply_pins(rail)}) == 1:
                want = len(pool)       # a rail of its own: every cap belongs here
            for cap in pool[:want]:
                pin = min(plist, key=lambda q: self.pins_taken.get((ic.ref, q), 0))
                self.pins_taken[(ic.ref, pin)] = self.pins_taken.get((ic.ref, pin), 0) + 1
                x, y = self.pin_pos(ic.ref, pin)
                self.decap_for = ic.ref
                spot = self.find_decap_spot(cap, x, y, placed)
                self.decap_for = None
                if spot is None:
                    self.unserved.add(ic.ref)
                    print(f"warning: no spot for {cap.ref} at {ic.ref}.{pin}", file=sys.stderr)
                    continue
                _, nx, ny, rot, side = spot
                self.attach_cap(cap, ic.ref, pin)
                self.put(cap, nx, ny, rot, side)
                self.pad_cache[cap.ref] = self.pads_abs(cap)
                placed.add(cap.ref)

    def attach_cap(self, cap, ic_ref, pin):
        cap.cap_target = (ic_ref, pin)
        self.caps_of.setdefault(ic_ref, []).append(cap)

    def place_decaps(self, decaps, placed):
        """Pair each decoupling cap with an unserved supply pin, then place it close."""
        unserved = {}
        for part in decaps:
            rail = self.rail_of(part)
            cand = [c for c in self.supply_pins(rail) if c[0] in placed]
            unserved[part.ref] = cand
        # ICs with more supply pins get proportionally more caps; serve those whose
        # nearest cap would otherwise be far first (most constrained first).
        decaps = sorted(decaps, key=lambda p: (len(unserved[p.ref]), p.ref))
        crowded = set()
        for part in decaps:
            cand = unserved[part.ref]
            if not cand:
                continue
            pins_taken = self.pins_taken
            ranked = []
            for ref, pin in cand:
                count = pins_taken.get((ref, pin), 0)
                x, y = self.pin_pos(ref, pin)
                # A pin already served costs 3 mm of pretend distance per cap.
                same_sheet = 0.0 if self.parts[ref].sheet == part.sheet else 2.0
                d = same_sheet + count * 3.0
                ranked.append((d + math.hypot(part.x - x, part.y - y) * 0.02, x, y, ref, pin))
            for _, x, y, ref, pin in sorted(ranked):      # the next pin if this one is full
                self.decap_for = ref
                spot = self.find_decap_spot(part, x, y, placed)
                self.decap_for = None
                if spot is None:
                    continue
                pins_taken[(ref, pin)] = pins_taken.get((ref, pin), 0) + 1
                self.attach_cap(part, ref, pin)
                _, nx, ny, rot, side = spot
                self.put(part, nx, ny, rot, side)
                self.pad_cache[part.ref] = self.pads_abs(part)
                placed.add(part.ref)
                break
            else:
                print(f"warning: {part.ref} has no spot within {DECOUPLE_RADIUS} mm "
                      f"of any {self.rail_of(part)} supply pin", file=sys.stderr)
                crowded.add(sorted(ranked)[0][3])
        missing = [p.ref for p in decaps if p.ref not in placed]
        if missing:
            raise MissingCaps(missing, crowded)

    def find_decap_spot(self, part, px, py, placed):
        """Back-side first: best spot with the rail pad within DECOUPLE_RADIUS of (px, py)."""
        best = None
        sides = ("F", "B") if self.top_only(part) else ("B", "F")
        ic = self.decap_for
        ic_side = self.parts[ic].side if ic else None
        if self.decap_under_ic and ic_side:
            sides = ("F", "B") if ic_side == "B" else ("B", "F")      # the other side first: under the IC
        for side in sides:
            if side == "B" and not part.both_sides:
                continue
            r = 0.0
            while r <= DECOUPLE_RADIUS + 3.0:
                steps = max(1, int(2 * math.pi * r / (GRID * 2)))
                for k in range(steps):
                    a = 2 * math.pi * k / steps
                    x = self.snap(px + r * math.cos(a))
                    y = self.snap(py + r * math.sin(a))
                    for rot in ROTS:     # all four: the rail pad should face the pin
                        if not self.legal(part, x, y, rot, side):
                            continue
                        dist = self.rail_pad_dist(part, x, y, rot, side, px, py)
                        if dist > DECOUPLE_RADIUS - 0.2:
                            continue
                        # Prefer the opposite side only slightly: under the IC.
                        cost = dist + (0.0 if side == sides[0] else 0.3)
                        if self.top_only(part):
                            cost = dist
                        if best is None or cost < best[0]:
                            best = (cost, x, y, rot, side)
                if best is not None and r >= 1.0:
                    return best
                r += 0.5
        return best

    def rail_pad_dist(self, part, x, y, rot, side, px, py):
        rail = self.rail_of(part)
        for entry in part.fp.pads:
            if part.pinnet.get(entry[0]) == rail:
                dx, dy = part.fp.pad_at(entry, rot, side)
                return math.hypot(x + dx - px, y + dy - py)
        return 1e9

    # ---- part nudges (task 5R11) ---------------------------------------------------
    NUDGE_MAX_AREA = LOCAL_LIFT_MAX_AREA      # only small parts (passives, decaps) are nudged

    def nudgeable(self, part):
        """A small, movable, placed part: not fixed or anchored, not an IC, under NUDGE_MAX_AREA mm2 of
        courtyard."""
        return (part.ref not in self.fixed and part.ref not in self.data.get("anchors", {})
                and not re.match(r"(U|X\d|HY|J|CN|BT|SW|Y)", part.ref)
                and self.box_area(part) < self.NUDGE_MAX_AREA and part.x is not None)

    def nudge_ok(self, part, x, y, rot, side):
        """Every placement rule for moving `part` (already put) to (x, y, rot, side): legal there with the part
        itself ignored (courtyards, keep-outs, the board edge, back-side and height rules, escape rings, through-hole
        pads), and, for a decoupling cap, its rail pad still within DECOUPLE_RADIUS of the supply pin it was
        nearest to (the 5 mm rule of test_decoupling_close)."""
        if not self.nudgeable(part):
            return False
        old = (part.x, part.y, part.rot, part.side)
        rail = self.rail_of(part)
        pin = None
        if rail:
            pins = [(self.rail_pad_dist(part, *old, *self.pin_pos(r, q)), r, q) for r, q in self.supply_pins(rail)
                    if self.parts[r].x is not None]
            pin = min(pins)[1:] if pins else None
        self.lift(part)
        try:
            ok = self.legal(part, x, y, rot, side, ignore=part.ref)
        finally:
            self.put(part, *old)
        if ok and pin is not None:
            ok = self.rail_pad_dist(part, x, y, rot, side, *self.pin_pos(*pin)) <= DECOUPLE_RADIUS - 0.1
        return ok

    def apply_nudges(self, nudges):
        """Move each part of `nudges` {ref: [x, y, rot, side]} there, each checked by nudge_ok first (in reference
        order); raises on a nudge that breaks a rule.  Returns the refs moved."""
        done = []
        for ref in sorted(nudges, key=build_pcb.natural_key):
            part = self.parts[ref]
            x, y, rot, side = nudges[ref]
            if not self.nudge_ok(part, float(x), float(y), int(rot), side):
                raise SystemExit(f"nudge {ref} to {nudges[ref]} breaks a placement rule")
            self.lift(part)
            self.put(part, float(x), float(y), int(rot), side)
            self.pad_cache[ref] = self.pads_abs(part)
            done.append(ref)
        return done

    # ---- simulated annealing -------------------------------------------------
    def decap_ok(self, part, x, y, rot, side):
        """A cap stays near its IC pin; an IC may not walk away from its caps."""
        if part.cap_target is not None:
            px, py = self.pin_pos(*part.cap_target)
            if self.rail_pad_dist(part, x, y, rot, side, px, py) > DECOUPLE_RADIUS - 0.1:
                return False
        for cap in self.caps_of.get(part.ref, ()):
            _, pin = cap.cap_target
            entry = next(e for e in part.fp.pads if e[0] == pin)
            dx, dy = part.fp.pad_at(entry, rot, side)
            cx, cy = self.pin_pos(cap.ref, self.rail_pin(cap))
            if math.hypot(x + dx - cx, y + dy - cy) > DECOUPLE_RADIUS - 0.1:
                return False
        return True

    def rail_pin(self, cap):
        rail = self.rail_of(cap)
        return next(pin for pin, net in cap.pinnet.items() if net == rail)

    def anneal(self, sweeps, t0=2.0, t1=0.05):
        # A part with no scored net would random-walk at zero cost, and a cap
        # only moves with its IC (try_rigid).
        movable = [p for p in self.parts.values()
                   if p.movable and p.nets and p.cap_target is None]
        rng = self.rng
        n = len(movable)
        accepted = 0
        tried = 0
        start = time.time()
        for sweep in range(sweeps):
            temp = t0 * (t1 / t0) ** (sweep / max(1, sweeps - 1))
            radius = max(2.0, 18.0 * (1 - sweep / sweeps))
            for _ in range(n):
                part = movable[rng.randrange(n)]
                tried += 1
                if rng.random() < 0.2:
                    accepted += self.try_swap(part, movable, temp)
                    continue
                accepted += self.try_move(part, radius, temp)
            if sweep % max(1, sweeps // 10) == 0:
                print(f"sweep {sweep}: wire {self.total_wire():.0f} "
                      f"temp {temp:.2f} t={time.time() - start:.0f}s", file=sys.stderr)
        return self.total_wire()

    def part_wire_now(self, part):
        return sum(self.net_hpwl(n, None) for n in part.nets)

    def total_wire(self):
        return sum(self.net_hpwl(n, None) for n in self.scored)

    def try_rigid(self, ic, radius, temp):
        """Translate an IC together with its decoupling caps."""
        rng = self.rng
        members = [ic] + self.caps_of[ic.ref]
        dx = self.snap(rng.uniform(-radius, radius))
        dy = self.snap(rng.uniform(-radius, radius))
        if rng.random() < 0.3:          # sometimes aim at the centre of its nets
            pts = [self.pin_pos(r, pin) for net in ic.nets
                   for r, pin in self.scored[net] if r != ic.ref]
            if pts:
                dx = self.snap(sum(q[0] for q in pts) / len(pts) - ic.x + rng.uniform(-2, 2))
                dy = self.snap(sum(q[1] for q in pts) / len(pts) - ic.y + rng.uniform(-2, 2))
        region = self.group_region(ic)
        if region and not (region[0] <= ic.x + dx <= region[2]
                           and region[1] <= ic.y + dy <= region[3]):
            return 0
        before = self.part_wire_now(ic)
        for part in members:
            self.lift(part)
        fits = all(self.legal(p, p.x + dx, p.y + dy, p.rot, p.side) for p in members)
        if fits:
            for part in members:
                part.x += dx
                part.y += dy
                self.pad_cache[part.ref] = self.pads_abs(part)
            delta = self.part_wire_now(ic) - before
            if delta <= 0 or rng.random() < math.exp(-delta / temp):
                for part in members:
                    self.put(part, part.x, part.y, part.rot, part.side)
                return 1
            for part in members:
                part.x -= dx
                part.y -= dy
                self.pad_cache[part.ref] = self.pads_abs(part)
        for part in members:
            self.put(part, part.x, part.y, part.rot, part.side)
        return 0

    def try_flip_front(self, ic, radius, temp):
        """Bring a top-only IC from the back to the front, moved by up to `radius`, with its decoupling caps.

        Flipping mirrors the IC's pads across its local x axis, so each cap goes to the mirror of its spot (in board
        y for an IC at 0 or 180 degrees, in board x at 90 or 270), turned either way round; a top-only cap comes to the
        front with it, any other cap keeps its side.  Every part must be legal and every cap still within reach of its
        pin; the move pays the wire change and the side costs (BACK_PENALTY per top-only part on the back).
        """
        dx = self.snap(self.rng.uniform(-radius, radius))
        dy = self.snap(self.rng.uniform(-radius, radius))
        region = self.group_region(ic)
        if region and not (region[0] <= ic.x + dx <= region[2] and region[1] <= ic.y + dy <= region[3]):
            return 0
        caps = self.caps_of[ic.ref]
        members = [ic] + caps
        old = {m.ref: (m.x, m.y, m.rot, m.side) for m in members}
        ox, oy = ic.x, ic.y
        before = self.part_wire_now(ic) + sum(self.side_cost(m) for m in members)
        for m in members:
            self.lift(m)
        moved = []
        ok = self.legal(ic, ox + dx, oy + dy, ic.rot, "F")
        if ok:
            self.put(ic, ox + dx, oy + dy, ic.rot, "F")
            self.pad_cache[ic.ref] = self.pads_abs(ic)
            moved.append(ic)
            for cap in caps:
                if ic.rot % 180 == 0:
                    cx, cy = cap.x + dx, self.snap(2 * oy - cap.y) + dy
                else:
                    cx, cy = self.snap(2 * ox - cap.x) + dx, cap.y + dy
                side = "F" if self.top_only(cap) else cap.side
                for rot in (cap.rot, (cap.rot + 180) % 360):
                    if self.legal(cap, cx, cy, rot, side) and self.decap_ok(cap, cx, cy, rot, side):
                        self.put(cap, cx, cy, rot, side)
                        self.pad_cache[cap.ref] = self.pads_abs(cap)
                        moved.append(cap)
                        break
                else:
                    ok = False
                    break
        if ok:
            delta = self.part_wire_now(ic) + sum(self.side_cost(m) for m in members) - before
            if delta <= 0 or self.rng.random() < math.exp(-delta / temp):
                return 1
        for m in moved:
            self.lift(m)
        for m in members:
            m.x, m.y, m.rot, m.side = old[m.ref]
            self.pad_cache[m.ref] = self.pads_abs(m)
            self.put(m, *old[m.ref])
        return 0

    def try_move(self, part, radius, temp):
        rng = self.rng
        if part.ref in self.caps_of:
            if part.side == "B" and self.top_only(part) and rng.random() < 0.25:
                return self.try_flip_front(part, radius, temp)
            return self.try_rigid(part, radius, temp)
        if rng.random() < 0.3:
            pts = []
            for net in part.nets:
                for r, pin in self.scored[net]:
                    if r != part.ref:
                        pts.append(self.pin_pos(r, pin))
            if pts:
                tx = sum(p[0] for p in pts) / len(pts)
                ty = sum(p[1] for p in pts) / len(pts)
            else:
                tx, ty = part.x, part.y
        else:
            tx, ty = part.x, part.y
        x = self.snap(tx + rng.uniform(-radius, radius))
        y = self.snap(ty + rng.uniform(-radius, radius))
        rot = rng.choice(self.rotations(part))
        side = part.side
        if part.both_sides and rng.random() < 0.15:
            side = "B" if side == "F" else "F"
        if self.top_only(part):     # it may come to the front, never go to the back
            side = "F" if part.side == "B" and rng.random() < 0.5 else part.side
        if not self.decap_ok(part, x, y, rot, side):
            return 0
        region = self.group_region(part)
        if region and not (region[0] <= x <= region[2] and region[1] <= y <= region[3]):
            return 0
        if not self.legal(part, x, y, rot, side, ignore=part.ref):
            return 0
        old = (part.x, part.y, part.rot, part.side)
        before = self.part_wire_now(part) + self.side_cost(part)
        self.lift(part)
        part.x, part.y, part.rot, part.side = x, y, rot, side
        self.pad_cache[part.ref] = self.pads_abs(part)
        after = self.part_wire_now(part) + self.side_cost(part)
        delta = after - before
        if delta <= 0 or rng.random() < math.exp(-delta / temp):
            self.put(part, part.x, part.y, part.rot, part.side)
            return 1
        part.x, part.y, part.rot, part.side = old
        self.pad_cache[part.ref] = self.pads_abs(part)
        self.put(part, *old)
        return 0

    def try_swap(self, part, movable, temp):
        other = None
        for _ in range(12):
            c = movable[self.rng.randrange(len(movable))]
            if c is not part and c.fp is part.fp and c.cap_target is None \
                    and part.cap_target is None and c.ref not in self.caps_of \
                    and part.ref not in self.caps_of:
                other = c
                break
        if other is None:
            return 0
        before = self.part_wire_now(part) + self.part_wire_now(other) + self.side_cost(part) \
            + self.side_cost(other)
        self.lift(part)
        self.lift(other)
        px, py, pr, ps = part.x, part.y, part.rot, part.side
        part.x, part.y, part.rot, part.side = other.x, other.y, other.rot, other.side
        other.x, other.y, other.rot, other.side = px, py, pr, ps
        self.pad_cache[part.ref] = self.pads_abs(part)
        self.pad_cache[other.ref] = self.pads_abs(other)
        after = self.part_wire_now(part) + self.part_wire_now(other) + self.side_cost(part) \
            + self.side_cost(other)
        delta = after - before
        good = delta <= 0 or self.rng.random() < math.exp(-delta / temp)
        if not good:
            part.x, part.y, part.rot, part.side, other.x, other.y, other.rot, other.side = \
                other.x, other.y, other.rot, other.side, part.x, part.y, part.rot, part.side
            self.pad_cache[part.ref] = self.pads_abs(part)
            self.pad_cache[other.ref] = self.pads_abs(other)
        self.put(part, part.x, part.y, part.rot, part.side)
        self.put(other, other.x, other.y, other.rot, other.side)
        return 1 if good else 0

    # ---- reports -------------------------------------------------------------
    def report(self):
        per_side = {"F": 0, "B": 0}
        for part in self.parts.values():
            per_side[part.side] += 1
        total = 0.0
        per_sheet = {}
        for net, pins in self.scored.items():
            length = self.mst(net, pins)
            total += length
            sheet = self.parts[pins[0][0]].sheet
            per_sheet[sheet] = per_sheet.get(sheet, 0.0) + length
        smd_back = sum(1 for p in self.parts.values() if p.side == "B" and not p.fp.is_tht)
        return {"ratsnest_mm": round(total, 1), "per_side": per_side, "smd_back": smd_back,
                "per_sheet": {k: round(v, 1) for k, v in sorted(per_sheet.items())}}

    def mst(self, net, pins):
        pts = [self.pin_pos(r, p) for r, p in pins]
        if len(pts) < 2:
            return 0.0
        best = {i: 1e18 for i in range(1, len(pts))}
        cur = 0
        total = 0.0
        while best:
            for i in list(best):
                d = abs(pts[cur][0] - pts[i][0]) + abs(pts[cur][1] - pts[i][1])
                if d < best[i]:
                    best[i] = d
            cur = min(best, key=best.get)
            total += best.pop(cur)
        return total


def write_placement(parts, fixed, path):
    rows = []
    for ref, value in fixed.items():
        rows.append((ref, value[4], value[5], value[6], value[3]))
    done = set(fixed)
    for ref in sorted(parts, key=build_pcb.natural_key):
        if ref in done:
            continue
        p = parts[ref]
        rows.append((ref, f"{p.x:g}", f"{p.y:g}", str(int(p.rot)), p.side))
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(["ref", "x", "y", "rotation", "side"])
        writer.writerows(rows)


def apply_overrides(placer, overrides):
    """Put single parts exactly where the routing task needed them.

    Applied after annealing so nothing else moves; legality is left to the
    placement tests (courtyards by DRC, sides, heights).
    """
    for ref, (x, y, rot, side) in overrides.items():
        if ref in placer.fixed:
            raise SystemExit(f"{ref} is fixed and cannot be overridden")
        part = placer.parts[ref]
        part.x, part.y, part.rot, part.side = float(x), float(y), int(rot), side


def variant_data(data, name):
    """The placement data for variant `name`: the base data ("A") with the variant's overlay laid over it.

    An overlay key replaces the base key, except: "groups" maps a group name to the fields that change (a new name
    adds a group), and a dict ("anchors", "sides", "spread", "overrides") is updated key by key, a null value
    deleting that key.  Keys starting with "_" are comments.
    """
    if name == "A":
        return data
    variants = data.get("variants", {})
    if name not in variants:
        raise SystemExit(f"no variant {name!r} in the placement data (have A, {', '.join(sorted(variants))})")
    out = copy.deepcopy({k: v for k, v in data.items() if k != "variants"})
    for key, value in variants[name].items():
        if key.startswith("_"):
            continue
        if key == "groups":
            by_name = {g["name"]: g for g in out["groups"]}
            for gname, fields in value.items():
                if gname not in by_name:
                    if not fields.get("refs") and not fields.get("sheets"):
                        raise SystemExit(f"variant {name!r}: group {gname!r} is not in the base data and names no refs "
                                         f"or sheets (a misspelt group name?)")
                    out["groups"].append({"name": gname, **fields})
                    continue
                for field, v in fields.items():
                    if v is None:
                        by_name[gname].pop(field, None)
                    else:
                        by_name[gname][field] = v
        elif isinstance(value, dict) and isinstance(out.get(key), dict):
            for k, v in value.items():
                if v is None:
                    out[key].pop(k, None)
                else:
                    out[key][k] = v
        else:
            out[key] = value
    return out


def read_placement(path):
    with open(path, newline="", encoding="utf-8") as handle:
        return {r["ref"]: (float(r["x"]), float(r["y"]), int(float(r["rotation"])), r["side"].strip().upper())
                for r in csv.DictReader(handle)}


def changed_footprints(parts, local):
    """Refs that keep their ref under a new footprint (a new part under an old ref, as J1500 USB-A -> HDMI-A in
    5R9): the variant's "changed" list (5R10 review M2: an explicit input, not read off the committed board, whose
    state would otherwise feed the placement).  Each must be a part of the design."""
    changed = sorted(local.get("changed", ()), key=build_pcb.natural_key)
    unknown = [r for r in changed if r not in parts]
    if unknown:
        raise SystemExit(f"\"changed\" names parts not in the design: {unknown}")
    return changed


def local_main(argv, data, variant, netlist, seed):
    """place.py --variant V where V has a "local" section: keep V's base placement and place only the new parts
    (Placer.run_local).  Deterministic: no random moves, every order by reference."""
    local = data["local"]
    base = read_placement(output_for(local["base"]))
    parts, nets, meta = load_design(netlist)
    placer = Placer(parts, nets, meta, data, read_fixed(), random.Random(seed))
    changed = changed_footprints(parts, local)
    result = placer.run_local(base, local, changed)
    # part nudges (task 5R11): small moves the router's closing step found, each checked against every rule
    result["nudged"] = placer.apply_nudges(local.get("nudges", {}))
    report = placer.report()
    report["local"] = {"base": local["base"], "changed_footprints": changed, **result}
    print(json.dumps(report, indent=2))
    if "--no-write" not in argv:
        out = Path(argv[argv.index("--output") + 1]) if "--output" in argv else output_for(variant)
        write_placement(parts, placer.fixed, out)


def output_for(variant):
    return OUTPUT if variant == "A" else OUTPUT.with_name(f"placement_{variant}.csv")


def main(argv):
    seed = int(argv[argv.index("--seed") + 1]) if "--seed" in argv else DEFAULT_SEED
    sweeps = int(argv[argv.index("--sweeps") + 1]) if "--sweeps" in argv else DEFAULT_SWEEPS
    variant = argv[argv.index("--variant") + 1] if "--variant" in argv else DEFAULT_VARIANT
    data_file = Path(argv[argv.index("--data") + 1]) if "--data" in argv else DATA
    data = variant_data(json.loads(data_file.read_text(encoding="utf-8")), variant)
    netlist = argv[argv.index("--netlist") + 1] if "--netlist" in argv else None
    if "--anchors" in argv:     # try-outs: extra anchor positions as a JSON object
        data["anchors"].update(json.loads(argv[argv.index("--anchors") + 1]))
    if data.get("local"):
        local_main(argv, data, variant, netlist, seed)
        return
    halo_ics = {}
    for _ in range(MAX_HALO_RETRIES):     # a halo costs wire length: use it only where needed
        parts, nets, meta = load_design(netlist)
        placer = Placer(parts, nets, meta, data, read_fixed(), random.Random(seed))
        placer.halo_ics = halo_ics
        try:
            placer.run()
            break
        except MissingCaps as err:
            print(f"{err}; widening the halo round {sorted(err.ics)}", file=sys.stderr)
            for ref in sorted(err.ics):
                halo_ics[ref] = halo_ics.get(ref, 0.0) + IC_HALO
    else:
        raise SystemExit("decoupling caps still unplaced after every retry")
    print("halo ICs:", dict(sorted(halo_ics.items())), file=sys.stderr)
    print("after legalise:", json.dumps(placer.report()), file=sys.stderr)
    placer.anneal(sweeps)
    apply_overrides(placer, data.get("overrides", {}))
    report = placer.report()
    print(json.dumps(report, indent=2))
    if "--no-write" not in argv:
        out = Path(argv[argv.index("--output") + 1]) if "--output" in argv else output_for(variant)
        write_placement(parts, placer.fixed, out)


if __name__ == "__main__":
    main(sys.argv[1:])
