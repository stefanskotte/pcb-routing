#!/usr/bin/env python3
"""Route hardware/2000ATX.kicad_pcb.  Runs after tools/build_pcb.py.

Run under KiCad's Python, which alone has pcbnew:
    /Applications/KiCad/KiCad.app/Contents/Frameworks/Python.framework/Versions/\
Current/bin/python3 tools/route.py [--board FILE] [--workdir DIR]

The board is the six-layer board tools/build_pcb.py builds: F.Cu, In1.Cu GND,
In2.Cu, In3.Cu, In4.Cu +5V (named PWR), B.Cu.  Routing layers: F.Cu, In2.Cu,
In3.Cu, B.Cu; the two planes are never routed on.

Steps, in order:
  1. Net classes in the project file: plane nets, power, clocks, chip RAM.
     If that changes the file, the script restarts so KiCad reads it.
  2. Fan-out: every SMD pad on a plane net gets a short locked stub and via
     (or a narrow pour where no track fits); so does every power pad with no
     room for a full-width track.  Stubs are 45-degree: straight, diagonal
     then straight, or an L with its corner mitred.
  3. Planes: In1.Cu all GND, In4.Cu all +5V.
     Stops unless every GND and +5V pad reaches its plane.
  4. Scripted routing (tools/grid_route.py, a deterministic 45-degree grid
     A*; no Freerouting, owner 2026-12-10), in stages, each net at its class
     width: the clocks (then frozen), the chip RAM nets together, the power
     nets, then everything else; then negotiated congestion (PathFinder) for
     what did not fit; then, when their settings are on (--params, part 8),
     last-mile rip-up of what is still failing and the per-net via
     optimiser; then the anti-jag straightening pass, run until it changes
     nothing; then plane repair (no plane cut into pieces by vias).
     --params FILE sets grid_route settings ({"LAST_MILE": 2, ...});
     --result FILE writes unrouted, vias, trackgeom counts, KiCad DRC,
     copper hash and the failing nets as JSON.
  5. The copper is written, the zones refilled, every fan-out checked to
     still reach its plane or via, dangling copper dropped by KiCad's own
     connectivity (undone if a connection is lost), and the board saved with
     its stackup.  summary.json in the work directory has the counts.

Same board in, same copper out.
"""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_pcb import (BOARD_FILE, CLEARANCE, CORNER_RADIUS, EDGE_CLEARANCE,  # noqa: E402
                       HOLE_TO_HOLE, MOUNTING_HOLES, TRACK_WIDTH, UUID_SEED, VIA_DIAMETER, VIA_DRILL, insert_stackup)

CACHE = Path.home() / ".cache" / "amidoodle"
# The design rules are build_pcb's: CLEARANCE, TRACK_WIDTH, VIA_DIAMETER,
# VIA_DRILL and HOLE_TO_HOLE (imported above).  Every via, routed or fan-out,
# is the one signal via.
EDGE_MARGIN = 0.6             # via centre to board edge
BOARD_SIZE = 170.0

PLANE_NETS = {"GND": "In1.Cu", "+5V": "In4.Cu"}          # In2, In3 for signals
COPPER_LAYERS = 6
PLANE_INSET = 0.3             # zone outline inside the board edge
PLANE_CLEARANCE = 0.2         # plane fill to other nets' copper
PLANE_MIN_THICKNESS = 0.25
PLANE_CLASS = "Plane"
POWER_WIDTH = 0.4
FINE_POWER_WIDTH = 0.3
POWER_NETS = ["+3V3", "+12V", "-12V"]
FINE_POWER_NETS = ["+3V3_CIA", "+1V2_CIA",
                   "VCBT_CIAA", "VCBT_CIAB", "+VID", "+AV", "+AUD", "-5V",
                   "/Power/+5VSB", "/Paula/+5VMOUSE"]
# The 28 MHz path: X1 OUT -> FB101 -> U109 (I0d, Zc) -> FB103 -> AgnusCLK; then
# the clocks to the Zorro slots.
CLOCK_NETS = ["Net-(X1-OUT)", "Net-(U109-I0d)", "Net-(U109-Zc)", "AgnusCLK",
              "_EC1", "_EC3", "ECDAC", "E7M"]
# Clock nets that end on a fine-pitch pin: routed like the clocks (first stage, frozen, 1 mm between turns) but at
# signal width and clearance, since a 0.2 mm track with 0.3 mm clearance cannot reach a 0.4 mm-pitch QFN pin.
# 5R9 review M7 / 5R10: HDMI_7M, the RP2350's XIN (U1600 pin 20) from Denise's 7M through U1602.
FINE_CLOCK_NETS = ["/HDMI/HDMI_7M"]
ALL_CLOCK_NETS = CLOCK_NETS + FINE_CLOCK_NETS
# The TMDS pairs (5R10, 5R11): each pair's two lines on the same layers, with the same via count and at most
# TMDS_SKEW_MM difference in length (283.75 Mb/s: far inside the skew budget).  Routed in their own stage right after
# the clocks and frozen like them (controller ruling 5R11): the second line of a pair beside the first
# (grid_route.route_pair), the shorter one lengthened with 45-degree bumps when the skew is still over.
DIFF_PAIRS = [(f"/HDMI/HDMI_TMDS_{lane}_P", f"/HDMI/HDMI_TMDS_{lane}_N") for lane in ("CK", "D0", "D1", "D2")]
TMDS_SKEW_MM = 5.0
TMDS_MIN_RUN = 1.0            # mm between turns on the TMDS lines: no staircase can form, so the second line needs no
                              # straighten (5R11 d42-dev: 0.51 left more pairs off the rule, 3 against 1)
# The HSTX lines, RP2350 pin to its 270 R series resistor (5R10 review M4): stubs of 1-9 mm, checked only for being
# short; the pair rule is the TMDS lines' (the connector side).
HSTX_LINES = [f"/HDMI/HDMI_HSTX_{lane}_{pol}" for lane in ("CK", "D0", "D1", "D2") for pol in ("P", "N")]
HSTX_MAX_MM = 10.0
CLOCK_CLEARANCE = 0.3
RAM_PARTS = ["U503", "U504", "U540", "U541"]
ANALOG_NETS = ["AUDIO", "AUDIN", "AUDOUT", "FLTLEFT", "FLTRIGHT", "RAWLEFT", "RAWRIGHT",
               "Vref", "Net-(U204A--)", "Net-(U204B--)",
               "/Video/RED", "/Video/GREEN", "/Video/BLUE"]

# A power pad whose neighbours leave no room for a POWER_WIDTH track gets a
# short narrow pour out to a via instead, since a pour is not a track.
POUR_WIDTH = 0.25             # zone outline width
POUR_CHECK_WIDTH = 0.2        # corridor kept clear, as for a track this wide
POUR_MIN_THICKNESS = 0.15
TRACK_MARGIN = 0.02           # a power track must clear neighbours by this extra
POUR_STUB_LENGTH = 0.75       # via centre past the pad's outer end
POUR_EXTRA_REACH = 8.0        # how far past that a fallback pour may go
VIA_IN_PAD_MIN = 2.0          # a pad at least this wide on both axes takes a via
SAME_NET_GAP = 0.05           # via edge to a same-net SMD pad it does not serve
GND_STUB_WIDTHS = (POWER_WIDTH, 0.3, 0.2)   # GND has no minimum beyond the rules
FANOUT_ATTEMPTS = 8           # retries, moving failed pads to the front
JOIN_RADIUS = 3.5             # reuse a same-net via or plated hole within this


def class_table(ram):
    """(class name, width, clearance, nets) for the project file."""
    return [
        (PLANE_CLASS, POWER_WIDTH, CLEARANCE, sorted(PLANE_NETS)),
        ("Power", POWER_WIDTH, CLEARANCE, POWER_NETS),
        ("FinePower", FINE_POWER_WIDTH, CLEARANCE, FINE_POWER_NETS),
        ("Clock", 0.2, CLOCK_CLEARANCE, CLOCK_NETS),
        ("FineClock", 0.15, CLEARANCE, FINE_CLOCK_NETS),
        ("Ram", 0.15, CLEARANCE, sorted(ram - set(ALL_CLOCK_NETS))),
    ]


def set_net_classes(project_file, ram):
    """Add the routing classes and their net patterns; idempotent.

    Returns True if the file changed.
    """
    project_file = Path(project_file)
    before = project_file.read_text(encoding="utf-8")
    data = json.loads(before)
    settings = data["net_settings"]
    default = next(c for c in settings["classes"] if c["name"] == "Default")
    names = {row[0] for row in class_table(ram)}
    settings["classes"] = [c for c in settings["classes"] if c["name"] not in names]
    patterns = []
    for name, width, clearance, nets in class_table(ram):
        entry = dict(default)
        entry.update(name=name, track_width=width, clearance=clearance,
                     via_diameter=VIA_DIAMETER, via_drill=VIA_DRILL)
        settings["classes"].append(entry)
        patterns += [{"netclass": name, "pattern": net} for net in nets]
    settings["netclass_patterns"] = patterns
    after = json.dumps(data, indent=2, ensure_ascii=False) + "\n"
    if after == before:
        return False
    project_file.write_text(after, encoding="utf-8")
    return True


# ---- fan-out --------------------------------------------------------------------

class Copper:
    """Spatial index of copper to keep clear of, per layer, in mm."""

    CELL = 2.0

    def __init__(self):
        self.cells = {}

    def _keys(self, box):
        x0, y0, x1, y1 = box
        for i in range(int(x0 // self.CELL), int(x1 // self.CELL) + 1):
            for j in range(int(y0 // self.CELL), int(y1 // self.CELL) + 1):
                yield i, j

    def add(self, layers, box, net, hole=False, shape=None):
        """`shape`, a KiCad SHAPE, makes the final test exact; `box` prefilters."""
        item = (frozenset(layers), box, net, hole, shape)
        for key in self._keys(box):
            self.cells.setdefault(key, []).append(item)

    def near(self, layers, box, margin):
        grown = (box[0] - margin, box[1] - margin, box[2] + margin, box[3] + margin)
        seen = set()
        for key in self._keys(grown):
            for item in self.cells.get(key, ()):
                if id(item) not in seen and item[0] & layers:
                    seen.add(id(item))
                    yield item


def rect_distance(px, py, box):
    dx = max(box[0] - px, 0, px - box[2])
    dy = max(box[1] - py, 0, py - box[3])
    return math.hypot(dx, dy)


def kicad_seg(a, b):
    import pcbnew
    return pcbnew.SEG(pcbnew.VECTOR2I(pcbnew.FromMM(a[0]), pcbnew.FromMM(a[1])),
                      pcbnew.VECTOR2I(pcbnew.FromMM(b[0]), pcbnew.FromMM(b[1])))


def collides(item, a, b, reach):
    """True if `item` comes within `reach` mm of segment a-b."""
    shape = item[4]
    if shape is not None:
        import pcbnew
        return shape.Collide(kicad_seg(a, b), pcbnew.FromMM(reach))
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    steps = max(1, int(length / 0.05))
    return any(rect_distance(a[0] + (b[0] - a[0]) * s / steps,
                             a[1] + (b[1] - a[1]) * s / steps, item[1]) < reach
               for s in range(steps + 1))


def segment_clear(copper, layers, a, b, half_width, net, gap):
    box = (min(a[0], b[0]) - half_width, min(a[1], b[1]) - half_width,
           max(a[0], b[0]) + half_width, max(a[1], b[1]) + half_width)
    return not any(collides(item, a, b, half_width + gap)
                   for item in copper.near(layers, box, gap + half_width)
                   if item[2] != net)


def hole_via_boxes():
    """Boxes covering every via centre whose copper would enter a mounting hole's keep-out ring (owner 2026-12-11:
    no via within place.HOLE_CLEAR of the hole's pad; tracks may pass): the ring grown by the via radius.  The one
    source for the fan-out's check and the router's ban, so the two cannot disagree."""
    import place
    rings = [(name, kind, (x, y, r + VIA_DIAMETER / 2))
             for name, kind, (x, y, r) in place.edge_keepouts({}, MOUNTING_HOLES) if kind == "circle"]
    return [box for _, box in place.keepout_boxes(rings)]


def in_hole_ring(x, y):
    """True when a via centred at (x, y) mm would reach into a mounting hole's keep-out ring."""
    return any(b[0] <= x <= b[2] and b[1] <= y <= b[3] for b in hole_via_boxes())


def forbid_hole_rings(router):
    for box in hole_via_boxes():
        router.forbid_vias(box)
    return router


def via_clear(copper, all_layers, centre, net, own_pad):
    radius = VIA_DIAMETER / 2
    x, y = centre
    if in_hole_ring(x, y):
        return False
    if not (EDGE_MARGIN <= x <= BOARD_SIZE - EDGE_MARGIN
            and EDGE_MARGIN <= y <= BOARD_SIZE - EDGE_MARGIN):
        return False
    box = (x - radius, y - radius, x + radius, y + radius)
    for item in copper.near(all_layers, box, radius + CLEARANCE + HOLE_TO_HOLE):
        _, item_box, item_net, item_hole, _ = item
        if item_box == own_pad:
            continue
        if item_net != net:
            spacing = radius + CLEARANCE
        elif item_hole:
            spacing = HOLE_TO_HOLE    # same net: only the drills must stay apart
        else:
            spacing = radius + SAME_NET_GAP
        if collides(item, centre, centre, spacing):
            return False
    return True


STUB_CHAMFERS = (0.5, 0.4)   # mm along each axis: the diagonal is 0.57 mm or more, over the 0.5 mm jog limit


def stub_paths(a, b):
    """Point lists from `a` to `b`, each segment at a multiple of 45 degrees
    and each bend 45 degrees (the owner's standard: no 90-degree bend):
    straight if the direction allows, else diagonal and straight, else an L
    whose corner is a 45-degree chamfer (STUB_CHAMFERS): straight, diagonal,
    straight, never a square L (owner, 2026-12-10)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    if abs(dx) < 1e-6 or abs(dy) < 1e-6 or abs(abs(dx) - abs(dy)) < 1e-6:
        return [[a, b]]
    run = min(abs(dx), abs(dy))
    sx, sy = math.copysign(1.0, dx), math.copysign(1.0, dy)
    paths = [[a, (a[0] + sx * run, a[1] + sy * run), b],
             [a, (b[0] - sx * run, b[1] - sy * run), b]]
    for chamfer in STUB_CHAMFERS:
        if chamfer >= min(abs(dx), abs(dy)) - 1e-6:
            continue
        # x first, then y; and y first, then x
        paths.append([a, (b[0] - sx * chamfer, a[1]), (b[0], a[1] + sy * chamfer), b])
        paths.append([a, (a[0], b[1] - sy * chamfer), (a[0] + sx * chamfer, b[1]), b])
    return paths


def pad_box(pad, mm):
    box = pad.GetBoundingBox()
    return (mm(box.GetLeft()), mm(box.GetTop()), mm(box.GetRight()), mm(box.GetBottom()))


def candidates(cx, cy, outward):
    """Via sites round a pad centre, nearest first, preferring `outward`."""
    sites = []
    radii = [0.6 + 0.1 * i for i in range(55)]
    for radius in radii:
        for step in range(36):
            angle = 2 * math.pi * step / 36
            dx, dy = math.cos(angle), math.sin(angle)
            alignment = dx * outward[0] + dy * outward[1]
            sites.append((radius - 0.5 * alignment, cx + radius * dx, cy + radius * dy))
    return [(x, y) for _, x, y in sorted(sites)]


def outward_direction(pad_centre, footprint_centre):
    dx, dy = pad_centre[0] - footprint_centre[0], pad_centre[1] - footprint_centre[1]
    length = math.hypot(dx, dy)
    if length < 1e-6:
        return (0.0, 0.0)
    if abs(dx) >= abs(dy):
        return (math.copysign(1.0, dx), 0.0)
    return (0.0, math.copysign(1.0, dy))


def layer_names(board, pcbnew, pad):
    return {board.GetStandardLayerName(layer)
            for layer in pad.GetLayerSet().CuStack()}


def pad_copper_layer(pad, pcbnew):
    """The copper layer of an SMD pad; pad.GetLayer() says F.Cu on flipped parts."""
    return pcbnew.B_Cu if pad.IsOnLayer(pcbnew.B_Cu) else pcbnew.F_Cu


def add_via(board, pcbnew, xy, net):
    via = pcbnew.PCB_VIA(board)
    via.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(xy[0]), pcbnew.FromMM(xy[1])))
    via.SetWidth(pcbnew.FromMM(VIA_DIAMETER))
    via.SetDrill(pcbnew.FromMM(VIA_DRILL))
    via.SetNet(net)
    via.SetLocked(True)
    board.Add(via)


def add_stub(board, pcbnew, a, b, width, layer, net):
    track = pcbnew.PCB_TRACK(board)
    track.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(a[0]), pcbnew.FromMM(a[1])))
    track.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(b[0]), pcbnew.FromMM(b[1])))
    track.SetWidth(pcbnew.FromMM(width))
    track.SetLayer(layer)
    track.SetNet(net)
    track.SetLocked(True)
    board.Add(track)


def add_pour_stub(board, pcbnew, layer, start, end, net, priority):
    """A narrow zone from the pad centre `start` to the via at `end`.

    The corridor was checked clear for a POUR_CHECK_WIDTH track, so the fill
    keeps at least the zone's minimum width all the way along.
    """
    zone = pcbnew.ZONE(board)
    zone.SetLayer(layer)
    zone.SetNet(net)
    zone.SetAssignedPriority(priority)
    zone.SetLocalClearance(pcbnew.FromMM(CLEARANCE))
    zone.SetMinThickness(pcbnew.FromMM(POUR_MIN_THICKNESS))
    zone.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)
    zone.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_NEVER)
    dx, dy = end[0] - start[0], end[1] - start[1]
    length = math.hypot(dx, dy) or 1.0
    ux, uy = dx / length, dy / length            # along
    half = POUR_WIDTH / 2
    px, py = -uy * half, ux * half                # across
    a = (start[0] - ux * half, start[1] - uy * half)
    b = (end[0] + ux * half, end[1] + uy * half)
    outline = zone.Outline()
    outline.NewOutline()
    for x, y in ((a[0] + px, a[1] + py), (b[0] + px, b[1] + py),
                 (b[0] - px, b[1] - py), (a[0] - px, a[1] - py)):
        outline.Append(pcbnew.FromMM(x), pcbnew.FromMM(y))
    board.Add(zone)


def leave_box(a, b, box):
    """The first point on segment a-b outside `box`, a lying inside it."""
    length = math.hypot(b[0] - a[0], b[1] - a[1])
    steps = max(1, int(length / 0.02))
    for step in range(steps + 1):
        t = step / steps
        x, y = a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t
        if not (box[0] <= x <= box[2] and box[1] <= y <= box[3]):
            return (x, y)
    return b


def pour_corridor(copper, layer_set, box, centre, site, net):
    """Points of a clear straight or L-shaped corridor from the pad to `site`."""
    half = POUR_CHECK_WIDTH / 2
    for points in ([centre, site],
                   [centre, (site[0], centre[1]), site],
                   [centre, (centre[0], site[1]), site]):
        first_out = leave_box(points[0], points[1], box)
        checked = [first_out] + points[1:]
        if all(segment_clear(copper, layer_set, a, b, half, net, CLEARANCE)
               for a, b in zip(checked, checked[1:]) if a != b):
            return [p for i, p in enumerate(points) if i == 0 or p != points[i - 1]]
    return None


def fan_out(board, pcbnew, first=()):
    """Stub and via for each SMD pad on a plane net, and a pour stub and via for
    each power pad too cramped for a full-width track.  Returns (done, failed).

    Pads named in `first` ("REF.PIN (NET)") go ahead of the others.
    """
    mm = pcbnew.ToMM
    all_layers = frozenset(board.GetStandardLayerName(layer)
                           for layer in board.GetEnabledLayers().CuStack())
    copper = Copper()
    anchors = {net: [] for net in PLANE_NETS}   # net -> plated connection points
    layer_anchors = {}                          # (net, layer) -> pads already on the plane
    work = []
    for footprint in board.GetFootprints():
        fp_pos = footprint.GetPosition()
        for pad in footprint.Pads():
            layers = layer_names(board, pcbnew, pad)
            box = pad_box(pad, mm)
            net = pad.GetNetname()
            pos = pad.GetPosition()
            hole = pad.GetAttribute() == pcbnew.PAD_ATTRIB_PTH
            extra = 0.0
            if layers:
                extra = max(0.0, mm(pad.GetOwnClearance(pad_copper_layer(pad, pcbnew)))
                            - CLEARANCE)
            shape = None
            if layers and not hole and extra == 0.0:
                shape = pad.GetEffectiveShape(pad_copper_layer(pad, pcbnew))
            copper.add(layers, (box[0] - extra, box[1] - extra,
                                box[2] + extra, box[3] + extra), net, hole, shape)
            if hole and net in anchors:
                anchors[net].append((mm(pos.x), mm(pos.y)))
            if pad.GetAttribute() == pcbnew.PAD_ATTRIB_SMD:
                if net in PLANE_NETS:
                    work.append((pad, box, footprint, (mm(fp_pos.x), mm(fp_pos.y)), "plane"))
                elif net in POWER_NETS:
                    work.append((pad, box, footprint, (mm(fp_pos.x), mm(fp_pos.y)), "power"))

    def place_via(site, net_name, net):
        add_via(board, pcbnew, site, net)
        copper.add(all_layers, (site[0] - 0.3, site[1] - 0.3,
                                site[0] + 0.3, site[1] + 0.3), net_name, True)
        if net_name in anchors:
            anchors[net_name].append(site)

    def place_stub(a, b, width, layer, layer_set, net_name, net):
        add_stub(board, pcbnew, a, b, width, layer, net)
        copper.add(layer_set, (min(a[0], b[0]) - width / 2, min(a[1], b[1]) - width / 2,
                               max(a[0], b[0]) + width / 2, max(a[1], b[1]) + width / 2),
                   net_name)

    # Tightest pads first, so they get their pick of the sites.
    def label(row):
        return f"{row[2].GetReference()}.{row[0].GetNumber()} ({row[0].GetNetname()})"

    work.sort(key=lambda row: (label(row) not in first,
                               min(row[1][2] - row[1][0], row[1][3] - row[1][1])))
    done, failed, pour_stubs = 0, [], 0
    for pad, box, footprint, fp_centre, kind in work:
        net_name, net = pad.GetNetname(), pad.GetNet()
        layer = pad_copper_layer(pad, pcbnew)
        layer_set = frozenset({board.GetStandardLayerName(layer)})
        pos = pad.GetPosition()
        centre = (mm(pos.x), mm(pos.y))
        widths = GND_STUB_WIDTHS if net_name == "GND" else (POWER_WIDTH,)

        # A power pad with room for a full-width track is the router's job.
        if kind == "power":
            if segment_clear(copper, layer_set, centre, centre,
                             POWER_WIDTH / 2 + TRACK_MARGIN, net_name, CLEARANCE):
                continue
        # A plated hole of the same net inside the pad already reaches the plane (inside the pad's shape, not
        # only its bounding box: a via beside a large round pad does not reach it; q1, BT800.2).
        if kind == "plane" and any(box[0] <= x <= box[2] and box[1] <= y <= box[3]
                                   and pad.HitTest(pcbnew.VECTOR2I(pcbnew.FromMM(x), pcbnew.FromMM(y)))
                                   for x, y in anchors[net_name]):
            done += 1
            continue
        if (kind == "plane" and min(box[2] - box[0], box[3] - box[1]) >= VIA_IN_PAD_MIN
                and via_clear(copper, all_layers, centre, net_name, box)):
            place_via(centre, net_name, net)
            done += 1
            continue

        def path_to(target, width):
            """Clear stub from the pad to `target` at 45-degree angles, or None."""
            half = width / 2
            for points in stub_paths(centre, target):
                if all(segment_clear(copper, layer_set, a, b, half, net_name, CLEARANCE)
                       for a, b in zip(points, points[1:])):
                    return points
            return None

        def draw(points, width):
            for a, b in zip(points, points[1:]):
                if a != b:
                    place_stub(a, b, width, layer, layer_set, net_name, net)

        placed = False
        if kind == "plane":
            # Reuse a plated hole or via nearby, or a same-layer pad already fanned out.
            reachable = anchors[net_name] + layer_anchors.get((net_name, layer), [])
            near = sorted((math.hypot(x - centre[0], y - centre[1]), x, y)
                          for x, y in reachable)
            for width in widths:
                for dist, x, y in near:
                    if dist > JOIN_RADIUS:
                        break
                    points = path_to((x, y), width)
                    if points:
                        draw(points, width)
                        placed = True
                        break
                if placed:
                    break

        if not placed:
            outward = outward_direction(centre, fp_centre)
            sites = [s for s in candidates(centre[0], centre[1], outward)
                     if via_clear(copper, all_layers, s, net_name, box)]
            if kind == "plane":
                for width in widths:
                    for site in sites:
                        points = path_to(site, width)
                        if points:
                            place_via(site, net_name, net)
                            draw(points, width)
                            placed = True
                            break
                    if placed:
                        break
        if not placed:
            # No track fits: a short narrow pour reaches the nearest free via site
            # along a straight or L-shaped corridor that is clear for a
            # POUR_CHECK_WIDTH track from where it leaves the pad.
            reach = max(box[2] - box[0], box[3] - box[1]) / 2 + POUR_STUB_LENGTH
            # Joining a same-net via or fanned-out pad first; else a new via.
            joins = []
            if kind == "plane":
                joins = sorted((math.hypot(x - centre[0], y - centre[1]), (x, y))
                               for x, y in anchors[net_name]
                               + layer_anchors.get((net_name, layer), []))
                joins = [(xy, False) for dist, xy in joins if 0 < dist <= JOIN_RADIUS]
            targets = joins + [(site, True) for site in sites
                               if math.hypot(site[0] - centre[0], site[1] - centre[1])
                               <= reach + POUR_EXTRA_REACH]
            for site, new_via in targets:
                points = pour_corridor(copper, layer_set, box, centre, site, net_name)
                if points is None:
                    continue
                if new_via:
                    place_via(site, net_name, net)
                half = POUR_WIDTH / 2
                for a, b in zip(points, points[1:]):
                    pour_stubs += 1
                    add_pour_stub(board, pcbnew, layer, a, b, net, 4 + pour_stubs)
                    copper.add(layer_set, (min(a[0], b[0]) - half, min(a[1], b[1]) - half,
                                           max(a[0], b[0]) + half, max(a[1], b[1]) + half),
                               net_name)
                placed = True
                break
        if placed and kind == "plane":
            layer_anchors.setdefault((net_name, layer), []).append(centre)
        if placed:
            done += 1
        else:
            failed.append(f"{footprint.GetReference()}.{pad.GetNumber()} ({net_name})")
    return done, failed


# ---- planes ---------------------------------------------------------------------

def add_planes(board, pcbnew):
    size = BOARD_SIZE - PLANE_INSET
    nets = board.GetNetsByName()
    for net_name, layer_name in PLANE_NETS.items():
        zone = pcbnew.ZONE(board)
        zone.SetLayer(getattr(pcbnew, layer_name.replace(".", "_")))
        zone.SetNet(nets[net_name])
        zone.SetAssignedPriority(0)
        zone.SetLocalClearance(pcbnew.FromMM(PLANE_CLEARANCE))
        zone.SetMinThickness(pcbnew.FromMM(PLANE_MIN_THICKNESS))
        zone.SetThermalReliefGap(pcbnew.FromMM(0.3))
        zone.SetThermalReliefSpokeWidth(pcbnew.FromMM(0.4))
        zone.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        outline = zone.Outline()
        outline.NewOutline()
        low = PLANE_INSET
        for x, y in ((low, low), (size, low), (size, size), (low, size)):
            outline.Append(pcbnew.FromMM(x), pcbnew.FromMM(y))
        board.Add(zone)


def plane_gaps(board, pcbnew, boxes=False):
    """Pads on a plane net that the filled plane does not reach, as REF.PIN; with `boxes`, as
    (net, (x0, y0, x1, y1) mm) round each such pad and its fan-out (the pad grown by GAP_REACH)."""
    board.BuildConnectivity()
    conn = board.GetConnectivity()
    gaps = []
    for net, layer_name in PLANE_NETS.items():
        layer = getattr(pcbnew, layer_name.replace(".", "_"))
        zone = next(z for z in board.Zones() if z.GetNetname() == net and z.GetLayer() == layer)
        reached = {item.m_Uuid.AsString() for item in conn.GetConnectedItems(zone)}
        for footprint in board.GetFootprints():
            for pad in footprint.Pads():
                if pad.GetNetname() != net or pad.m_Uuid.AsString() in reached:
                    continue
                if boxes:
                    b = pad.GetBoundingBox()
                    gaps.append((net, (pcbnew.ToMM(b.GetLeft()) - GAP_REACH, pcbnew.ToMM(b.GetTop()) - GAP_REACH,
                                       pcbnew.ToMM(b.GetRight()) + GAP_REACH, pcbnew.ToMM(b.GetBottom()) + GAP_REACH)))
                else:
                    gaps.append(f"{footprint.GetReference()}.{pad.GetNumber()}")
    return gaps


GAP_REACH = 1.5               # mm round a plane pad the plane no longer reaches: its fan-out stub and via


def pour_stubs(board):
    """The fan-out pours: every copper zone above the planes' priority 0."""
    return [z for z in board.Zones()
            if not z.GetIsRuleArea() and z.GetAssignedPriority() > 0]


def pour_gaps(board, pcbnew):
    """Fan-out pours on a power net that no longer join a pad to a via."""
    board.BuildConnectivity()
    conn = board.GetConnectivity()
    gaps = []
    for zone in pour_stubs(board):
        if zone.GetNetname() in PLANE_NETS:
            continue          # plane_gaps checks those pads against their plane
        kinds = {item.Type() for item in conn.GetConnectedItems(zone)}
        if pcbnew.PCB_PAD_T not in kinds or pcbnew.PCB_VIA_T not in kinds:
            box = zone.GetBoundingBox()
            gaps.append(f"{zone.GetNetname()} pour at ({pcbnew.ToMM(box.GetCenter().x):.2f}, "
                        f"{pcbnew.ToMM(box.GetCenter().y):.2f})")
    return gaps


def fanout_gaps(board, pcbnew):
    """Fan-outs broken since they were made: plane pads off their plane, and
    power pours cut from their via.  Checked after every import."""
    return plane_gaps(board, pcbnew) + pour_gaps(board, pcbnew)


def fill_zones(board, pcbnew):
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())


# ---- phases ---------------------------------------------------------------------

def ram_nets(board):
    """Signal nets touching the chip RAM parts."""
    nets = set()
    for ref in RAM_PARTS:
        footprint = board.FindFootprintByReference(ref)
        if footprint is None:
            raise SystemExit(f"{ref} not on the board")
        for pad in footprint.Pads():
            name = pad.GetNetname()
            if name and not name.startswith("unconnected-"):
                nets.add(name)
    return nets - set(PLANE_NETS) - set(POWER_NETS) - set(FINE_POWER_NETS)


def unrouted_count(board):
    board.BuildConnectivity()
    return board.GetConnectivity().GetUnconnectedCount(False)


UUID_SALT = b"tools/route.py: new items"


def uuid_seed(data):
    """The UUID generator's seed for a run whose input board file is `data`: from a hash of that input, never
    build_pcb's UUID_SEED.

    Every track, via and pour a run adds gets a UUID from KiCad's generator.  Unseeded, those are random, so the
    same board in gives a different file out (d21 and d22: the same copper, different files).  Seeded with
    build_pcb's own seed, the run replays build_pcb's sequence and repeats UUIDs already on the board (review of
    fix round 1).  Seeded from the input, each input has its own sequence: a fresh run from the repository board
    is repeatable, and a run over an earlier run's output starts from a different input and so a different
    sequence.  (pcbnew does not let Python set an item's UUID, so per-item UUIDs from a hash would mean rewriting
    the saved file.)  `check_unique_uuids` before every save refuses a collision rather than writing it."""
    import hashlib
    seed = int.from_bytes(hashlib.sha256(UUID_SALT + data).digest()[:4], "big")
    return seed ^ 1 if seed == UUID_SEED else seed


def seed_uuids(pcbnew, data):
    pcbnew.KIID.SeedGenerator(uuid_seed(data))


def board_uuids(board):
    """UUIDs of every item on the board: tracks, vias, zones, drawings, footprints, their pads and drawings."""
    out = []
    for item in list(board.GetTracks()) + list(board.Zones()) + list(board.GetDrawings()):
        out.append(item.m_Uuid.AsString())
    for fp in board.GetFootprints():
        out.append(fp.m_Uuid.AsString())
        out += [p.m_Uuid.AsString() for p in fp.Pads()]
        out += [g.m_Uuid.AsString() for g in fp.GraphicalItems()]
    return out


def check_unique_uuids(board):
    seen, dup = set(), []
    for uid in board_uuids(board):
        if uid in seen:
            dup.append(uid)
        seen.add(uid)
    if dup:
        raise SystemExit(f"{len(dup)} UUIDs on more than one item, first {dup[:5]}: not saved")


def save(board, pcbnew, path):
    """Saving drops the stackup, so inserting it stays the last step.  Refuses a board with a duplicated UUID."""
    check_unique_uuids(board)
    if not pcbnew.SaveBoard(str(path), board, True):
        raise SystemExit(f"could not save {path}")
    insert_stackup(path)


# ---- routing ---------------------------------------------------------------------

CLOCK_MIN_RUN = 1.0           # mm between turns on the clock nets: no staircase (trackgeom STAIR_SEG_MAX)


def net_rules(ram):
    """{net: (track width, clearance)} from the class table."""
    rules = {}
    for _, width, clearance, nets in class_table(ram):
        for net in nets:
            rules[net] = (width, clearance)
    return rules


def stages(board, router, ram):
    """[(stage name, [nets in routing order], freeze after)] and the plans of every net to route."""
    import grid_route
    grid_route.MIN_RUN_NETS.update({net: CLOCK_MIN_RUN for net in ALL_CLOCK_NETS})
    grid_route.MIN_RUN_NETS.update({net: TMDS_MIN_RUN for pair in DIFF_PAIRS for net in pair})
    by_net = {}
    for index, (_, net, _) in enumerate(router.pads):
        if net and not net.startswith("unconnected-") and net not in PLANE_NETS:
            by_net.setdefault(net, []).append(index)
    board.BuildConnectivity()
    plans = {}
    for net in sorted(by_net):
        plan = grid_route.NetPlan(router, net, by_net[net])
        if len(plan.clusters) > 1:
            plans[net] = plan

    def spread(net):
        xs = [router.pads[k][0].GetPosition().x for k in by_net[net]]
        ys = [router.pads[k][0].GetPosition().y for k in by_net[net]]
        return (max(xs) - min(xs) + max(ys) - min(ys)) / 1e6

    return stage_lists(plans, ram, spread), plans


def stage_lists(nets, ram, spread):
    """[(stage name, [nets in routing order], freeze after)] for the nets to route (`nets`), the RAM nets and
    `spread`(net), the key that orders the RAM and the rest stages (shortest first)."""
    clocks = [n for n in ALL_CLOCK_NETS if n in nets]
    # each pair's P then N, right after the clocks; a pair goes in whole or not at all (a board without the HDMI
    # block has none)
    tmds = [n for pair in DIFF_PAIRS if all(x in nets for x in pair) for n in pair]
    ram_order = sorted((n for n in ram if n in nets and n not in clocks and n not in tmds),
                       key=lambda n: (spread(n), n))
    power = [n for n in POWER_NETS + FINE_POWER_NETS if n in nets]
    done = set(clocks) | set(tmds) | set(ram_order) | set(power)
    rest = sorted((n for n in nets if n not in done), key=lambda n: (spread(n), n))
    return [("critical", clocks, True), ("tmds", tmds, True), ("ram", ram_order, False), ("power", power, False),
            ("rest", rest, False)]


def fixed_line_metrics(board, nets):
    """{net: (layer indices, vias, length mm)} of the copper already on the board (fan-out) for `nets`, in
    grid_route.ROUTE_LAYERS order: the part of a line the router does not draw."""
    import grid_route
    index = {board.GetLayerID(n): k for k, n in enumerate(grid_route.ROUTE_LAYERS)}
    out = {n: [set(), 0, 0.0] for n in nets}
    for t in board.GetTracks():
        rec = out.get(t.GetNetname())
        if rec is None:
            continue
        if t.GetClass() == "PCB_VIA":
            rec[1] += 1
        else:
            if t.GetLayer() in index:
                rec[0].add(index[t.GetLayer()])
            rec[2] += t.GetLength() / 1e6
    return {n: (sorted(v[0]), v[1], v[2]) for n, v in out.items()}


def route_tmds(board, router, plans, nets, log=lambda m: print(m, flush=True)):
    """The TMDS stage (5R11): the pairs of DIFF_PAIRS in `nets` routed by grid_route.route_pairs.  Returns
    ({net: connections failed}, [one row per pair])."""
    import grid_route
    fixed = fixed_line_metrics(board, nets)
    failing, rows = {}, []
    pairs = [(p_net, n_net) for p_net, n_net in DIFF_PAIRS if p_net in nets and n_net in nets]
    results = grid_route.route_pairs(router, plans, pairs, TMDS_SKEW_MM, extra=fixed, log=log)
    for (p_net, n_net), res in results.items():
        failing.update(res["failed"])
        (lp, vp, sp), (ln, vn, sn) = res["metrics"][p_net], res["metrics"][n_net]
        rows.append({"pair": p_net, "first": res["first"], "try": res["try"], "beside": res["beside"],
                     "faults": res["faults"], "lengthened": res["lengthened"],
                     "layers": [lp, ln], "vias": [vp, vn], "lengths": [round(sp, 2), round(sn, 2)],
                     "skew": round(abs(sp - sn), 2)})
        log(f"tmds: {rows[-1]}")
    return failing, rows


def file_sha256(path):
    import hashlib
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def git_revision():
    """HEAD, with "+dirty" when the router's code or tests have uncommitted changes."""
    import subprocess
    root = Path(__file__).resolve().parent.parent
    head = subprocess.run(["git", "-C", str(root), "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    dirty = subprocess.run(["git", "-C", str(root), "status", "--porcelain", "--", "tools", "tests"],
                           capture_output=True, text=True).stdout.strip()
    return head + ("+dirty" if dirty else "")


def provenance(board_path, params, argv):
    """What produced a run's copper: the input board's hash, the code revision, every router setting."""
    import grid_route
    return {"board": str(board_path), "board_sha256": file_sha256(board_path), "git": git_revision(),
            "params": params, "settings": grid_route.settings(), "argv": list(argv)}


def save_state(path, data, router=None, inputs=()):
    """A saved run state (stages.json, negotiated.json), with the router's history grid beside it when `router`
    is given (<name>.hist.z, its SHA-256 in the JSON).  Refuses to write over any of `inputs`: a run that
    resumes from a state must not overwrite it, or running the same command twice resumes twice."""
    import zlib
    path = Path(path)
    for src in inputs:
        if path.resolve() == Path(src).resolve():
            raise SystemExit(f"refusing to write {path} over this run's own input: give another --workdir")
    data = dict(data)
    if router is not None:
        hist = zlib.compress(router.history_bytes(), 1)
        hist_path = path.with_name(path.stem + ".hist.z")
        if any(hist_path.resolve() == Path(src).with_name(Path(src).stem + ".hist.z").resolve() for src in inputs):
            raise SystemExit(f"refusing to write {hist_path} over this run's own input")
        hist_path.write_bytes(hist)
        data["history"] = {"file": hist_path.name, "sha256": __import__("hashlib").sha256(hist).hexdigest()}
    path.write_text(json.dumps(data), encoding="utf-8")


def load_state(path, router=None, board_sha256=None):
    """A saved run state; refused when it was made from another board (or has no provenance to check).  With
    `router`, its history grid is restored."""
    import hashlib
    import zlib
    path = Path(path)
    data = json.loads(path.read_text(encoding="utf-8"))
    made_from = (data.get("provenance") or {}).get("board_sha256")
    if board_sha256 is not None and made_from != board_sha256:
        raise SystemExit(f"{path} was made from another board ({made_from}), not this one ({board_sha256})")
    if router is not None:
        if "history" not in data:
            raise SystemExit(f"{path} has no history grid: it cannot be resumed exactly")
        raw = (path.parent / data["history"]["file"]).read_bytes()
        if hashlib.sha256(raw).hexdigest() != data["history"]["sha256"]:
            raise SystemExit(f"{data['history']['file']} does not match {path}")
        router.set_history(zlib.decompress(raw))
    return data


def source_record(path, data):
    """A resumed run's source: the file, its hash and the provenance it carries (a chain, when it was itself
    resumed)."""
    return {"path": str(path), "sha256": file_sha256(path), "provenance": data.get("provenance")}


def route_board(board, pcbnew, args, ram, summary):
    """Stages, rip-up, straightening; the copper is written to `board`."""
    import grid_route
    started = time.time()
    router = grid_route.Router(board, net_rules(ram), default_rule=(TRACK_WIDTH, CLEARANCE),
                               via=(VIA_DIAMETER, VIA_DRILL), hole_to_hole=HOLE_TO_HOLE,
                               edge_clearance=EDGE_CLEARANCE, corner_radius=CORNER_RADIUS)
    forbid_hole_rings(router)
    plan_stages, plans = stages(board, router, ram)
    order = [n for _, nets, _ in plan_stages for n in nets]
    summary["connections"] = sum(len(plans[n].clusters) - 1 for n in order)
    failing = {}
    prov = summary.setdefault("provenance", {})
    inputs = [x for x in (args.from_stages, args.from_negotiated) if x]
    if args.from_stages:
        saved = load_state(args.from_stages, board_sha256=prov.get("board_sha256"))
        prov.setdefault("sources", []).append(source_record(args.from_stages, saved))
        for net, rec in sorted(saved["frozen"].items()):
            router.add_routed(net, *grid_route.load_copper(rec))
        grid_route.freeze(router, sorted(saved["frozen"]))
        for net, rec in sorted(saved["routed"].items()):
            router.add_routed(net, *grid_route.load_copper(rec))
        failing = saved["failing"]
        summary["phases"] += saved["phases"]
        summary["from_stages"] = str(args.from_stages)
    for name, nets, frozen in ([] if args.from_stages else plan_stages):
        t0, made = time.time(), 0
        pairs = None
        if name == "tmds":
            # pairs, straightened in route_pair before any bump: a straighten now would take the bumps out
            stage_failing, pairs = route_tmds(board, router, plans, nets)
            failing.update(stage_failing)
            made = sum(len(plans[n].clusters) - 1 for n in nets) - sum(stage_failing.values())
            grid_route.freeze(router, nets)
        for k, net in enumerate(nets if pairs is None else [], 1):
            if k % (4 * grid_route.PROGRESS_EVERY) == 0:
                print(f"stage {name}: {k} of {len(nets)} nets, {time.time() - t0:.0f} s", flush=True)
            res = grid_route.route_net(router, plans[net])
            made += res["made"]
            if res["failed"]:
                failing[net] = len(res["failed"])
        if frozen and pairs is None:
            # straightened now: frozen copper is fixed from here on
            for _ in range(4):
                if not grid_route.straighten(router, nets):
                    break
            grid_route.freeze(router, nets)
        row = {"name": name, "nets": len(nets), "made": made,
               "failed": sum(failing.get(n, 0) for n in nets), "seconds": round(time.time() - t0, 1)}
        if pairs is not None:
            row["pairs"] = pairs
        summary["phases"].append(row)
        print(f"stage {name}: {row}", flush=True)
    if not args.from_stages:
        save_state(args.workdir / "stages.json", {
            "routed": router.routed, "frozen": getattr(router, "frozen", {}), "failing": failing,
            "phases": summary["phases"], "provenance": prov}, inputs=inputs)
    t0 = time.time()
    frozen_nets = {n for _, nets, fz in plan_stages if fz for n in nets}
    cp = {}

    def keep_checkpoint(state):          # the state before the settling, to resume from exactly
        cp["state"] = state
        cp["routed"] = {n: {"segs": list(r["segs"]), "vias": list(r["vias"])} for n, r in router.routed.items()}
    if args.from_negotiated:
        # the history grid comes back with the copper, so what follows (last-mile, plane repair's negotiation)
        # is what an uninterrupted run would do
        saved = load_state(args.from_negotiated, router=router, board_sha256=prov.get("board_sha256"))
        prov.setdefault("sources", []).append(source_record(args.from_negotiated, saved))
        router.rip(sorted(router.routed))
        summary["phases"] = saved["phases"]
        summary["from_negotiated"] = str(args.from_negotiated)
        if args.continue_negotiation:
            # further rounds, from the copper and state before the saved run's settling: as if it had not stopped
            for net, rec in sorted(saved["checkpoint"]["routed"].items()):
                router.add_routed(net, *grid_route.load_copper(rec))
            rip = grid_route.negotiate(router, plans, order, [], resume=saved["checkpoint"]["state"],
                                       checkpoint=keep_checkpoint)
            left = {n: v for n, v in failing.items() if n in frozen_nets}
            left.update(rip["left"])
            summary["phases"] = [ph for ph in summary["phases"] if ph.get("name") != "negotiate"]
            summary["phases"].append({"name": "negotiate", "iterations": rip["iterations"],
                                      "history": rip["history"], "failing_after": sum(left.values()),
                                      "resumed_from": str(args.from_negotiated),
                                      "seconds": round(time.time() - t0, 1)})
            print(f"negotiate (continued): {summary['phases'][-1]}", flush=True)
            save_state(args.workdir / "negotiated.json", {
                "routed": router.routed, "left": left, "phases": summary["phases"], "checkpoint": cp,
                "provenance": prov}, router=router, inputs=inputs)
        else:
            for net, rec in sorted(saved["routed"].items()):
                router.add_routed(net, *grid_route.load_copper(rec))
            left = dict(saved["left"])
    else:
        queue = [n for n in order if n in failing and n not in frozen_nets]
        rip = grid_route.negotiate(router, plans, order, queue, start_failed={n: failing[n] for n in queue},
                                   checkpoint=keep_checkpoint)
        left = {n: v for n, v in failing.items() if n in frozen_nets}
        left.update(rip["left"])
        summary["phases"].append({"name": "negotiate", "iterations": rip["iterations"], "history": rip["history"],
                                  "failing_before": sum(failing.values()),
                                  "failing_after": sum(left.values()), "seconds": round(time.time() - t0, 1)})
        print(f"negotiate: {summary['phases'][-1]}", flush=True)
        save_state(args.workdir / "negotiated.json", {
            "routed": router.routed, "left": left, "phases": summary["phases"], "checkpoint": cp,
            "provenance": prov}, router=router, inputs=inputs)
    left = after_negotiation(router, plans, order, left, frozen_nets, summary)
    import trackgeom
    before = trackgeom.per_net(*grid_route.geometry_records(router))
    t0 = time.time()
    passes = []
    for _ in range(4):
        changed = grid_route.straighten(router)
        passes.append(len(changed))
        if not changed:
            break
    summary["phases"].append({"name": "straighten", "nets_changed_per_pass": passes,
                              "seconds": round(time.time() - t0, 1)})
    print(f"straighten: nets changed per pass {passes}", flush=True)
    after = trackgeom.per_net(*grid_route.geometry_records(router))
    per_net = {net: {"before": before.get(net), "after": after.get(net)} for net in sorted(set(before) | set(after))}
    (args.workdir / "straighten_per_net.json").write_text(json.dumps(per_net, indent=1), encoding="utf-8")
    summary["straighten_totals"] = {
        "before": {k: sum(v[k] for v in before.values()) for k in ("segments", "bends")},
        "after": {k: sum(v[k] for v in after.values()) for k in ("segments", "bends")}}
    summary["failing"] = dict(sorted(left.items()))
    summary["route_seconds"] = round(time.time() - started, 1)
    return router, plans, order


def after_negotiation(router, plans, order, left, frozen, summary, label=""):
    """Last-mile rip-up and the per-net via optimiser (part 8), each when its grid_route setting is on; returns
    the nets still failing."""
    import grid_route
    if grid_route.LAST_MILE:
        t0 = time.time()
        lm = grid_route.last_mile(router, plans, order, {n: v for n, v in left.items() if n not in frozen}, frozen)
        left = {n: v for n, v in left.items() if n in frozen}
        left.update(lm["left"])
        summary["phases"].append({"name": "last_mile" + label, "failing_after": sum(left.values()),
                                  "kept": [r for r in lm["rows"] if r[5]], "tries": len(lm["rows"]),
                                  "seconds": round(time.time() - t0, 1)})
        print(f"last-mile{label}: {summary['phases'][-1]}", flush=True)
    if grid_route.VIA_OPT_COST and not label:
        t0 = time.time()
        vo = grid_route.optimise_vias(router, plans, order, left, frozen)
        summary["phases"].append({"name": "via_opt", **vo, "seconds": round(time.time() - t0, 1)})
        print(f"via optimiser: {summary['phases'][-1]}", flush=True)
    return left


def write_routed(board, router):
    import grid_route
    frozen = getattr(router, "frozen", {})
    grid_route.write_copper(router, board)
    grid_route.write_copper(router, board, nets=frozen, source=frozen)


def repair_planes(board, pcbnew, args, router, plans, order, summary):
    """Plane pieces cut off by rings of other nets' vias, and plane pads whose thermal spokes those vias starve:
    forbid vias round each, re-route the nets with vias there (clean first, then negotiation), and look again.
    The copper is on the board afterwards."""
    import grid_route
    rounds = []
    for _ in range(PLANE_REPAIRS):
        write_routed(board, router)
        fill_zones(board, pcbnew)
        islands = [(net, box, ISLAND_GUARD, rings) for net, box, rings in plane_islands(board, pcbnew, rings=True)]
        # a plane pad the plane no longer reaches (other nets' vias crowd its fan-out via, so the fill round it
        # falls under the minimum width and goes): treated like a starved thermal
        islands += [(net, box, THERMAL_GUARD) for net, box in plane_gaps(board, pcbnew, boxes=True)]
        islands += [(net, box, THERMAL_GUARD) for net, box in starved_thermals(board, pcbnew, args.workdir,
                                                                                 args.board.with_suffix(".kicad_pro"))]
        if not islands:
            break
        remove_routed(board)
        vias = [(net, *router.xy(*v)) for net, rec in sorted(router.routed.items()) for v in rec["vias"]]
        nets = set()
        for island in islands:
            guard = island[2] if len(island) > 2 else ISLAND_GUARD
            x0, y0, x1, y1 = island[1]
            box = (x0 - guard, y0 - guard, x1 + guard, y1 + guard)
            router.forbid_vias(box)
            # an island: only the nets whose vias ring it (their antipads are its edge) are re-routed; a starved
            # thermal, or an island no routed via touches: every net with a via round it
            touching = touching_nets(island[3], vias, island[0], ISLAND_REACH) if len(island) > 3 else set()
            nets |= touching or {net for net, x, y in vias
                                 if box[0] <= x <= box[2] and box[1] <= y <= box[3]}
        rank = {n: k for k, n in enumerate(order)}
        nets = sorted(nets, key=lambda n: rank.get(n, 1 << 30))
        router.rip(nets)
        failing = [n for n in nets if grid_route.route_net(router, plans[n])["failed"]]
        rip = grid_route.negotiate(router, plans, order, failing, iterations=8)
        for n in nets:
            summary["failing"].pop(n, None)
        summary["failing"].update(rip["left"])
        frozen = set(getattr(router, "frozen", {}))
        summary["failing"] = after_negotiation(router, plans, order, summary["failing"], frozen, summary,
                                               label=f" (repair {len(rounds) + 1})")
        # the re-routed copper is straightened too (the next round checks the planes on what is saved)
        passes = []
        for _ in range(4):
            passes.append(len(grid_route.straighten(router)))
            if not passes[-1]:
                break
        rounds.append({"islands": [list(i[:2]) for i in islands], "rerouted": nets,
                       "failing_after": sum(summary["failing"].values()), "straightened": passes})
        print(f"plane repair: {rounds[-1]}", flush=True)
    else:
        write_routed(board, router)
        fill_zones(board, pcbnew)
    summary["plane_repairs"] = rounds
    # what the last round left (nothing, when the loop ended by finding nothing)
    summary["planes_left"] = [list(i) for i in plane_islands(board, pcbnew)]
    summary["starved_thermals_left"] = [list(i) for i in starved_thermals(
        board, pcbnew, args.workdir, args.board.with_suffix(".kicad_pro"))] if rounds else []


PLANE_REPAIRS = 4             # rounds of plane-island repair
ISLAND_GUARD = 0.8            # mm round an island where no new via may go


ISLAND_REACH = VIA_DIAMETER / 2 + PLANE_CLEARANCE + PLANE_MIN_THICKNESS   # via centre to the island edge it cuts


def touching_nets(rings, vias, plane_net, reach=ISLAND_REACH):
    """Nets (other than the plane's) with a via whose centre is within `reach` mm of an island's edge: the vias
    whose antipads cut the island off.  `rings`: the island's outline and holes, [[(x, y) mm]]; `vias`:
    [(net, x, y) mm]."""
    def near(x, y, ring):
        for k, (ax, ay) in enumerate(ring):
            bx, by = ring[k - 1]
            dx, dy = bx - ax, by - ay
            t = ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy) if dx or dy else 0.0
            t = min(1.0, max(0.0, t))
            if math.hypot(x - ax - t * dx, y - ay - t * dy) <= reach:
                return True
        return False
    return {net for net, x, y in vias if net != plane_net and any(near(x, y, ring) for ring in rings)}


def plane_islands(board, pcbnew, rings=False):
    """[(net, (x0, y0, x1, y1) mm)] of every plane piece but the largest, per plane; with `rings`, each also has
    the piece's outline and holes, [[(x, y) mm]]."""
    out = []
    for net, layer_name in PLANE_NETS.items():
        layer = getattr(pcbnew, layer_name.replace(".", "_"))
        for zone in board.Zones():
            if zone.GetIsRuleArea() or zone.GetNetname() != net or zone.GetLayer() != layer \
                    or zone.GetAssignedPriority() != 0:
                continue
            fill = zone.GetFilledPolysList(layer)
            pieces = sorted(range(fill.OutlineCount()), key=lambda k: -fill.Outline(k).Area())
            for k in pieces[1:]:
                box = fill.Outline(k).BBox()
                row = (net, (pcbnew.ToMM(box.GetLeft()), pcbnew.ToMM(box.GetTop()),
                             pcbnew.ToMM(box.GetRight()), pcbnew.ToMM(box.GetBottom())))
                if rings:
                    chains = [fill.Outline(k)] + [fill.Hole(k, h) for h in range(fill.HoleCount(k))]
                    row += ([[(pcbnew.ToMM(c.CPoint(p).x), pcbnew.ToMM(c.CPoint(p).y))
                              for p in range(c.PointCount())] for c in chains],)
                out.append(row)
    return out


THERMAL_GUARD = 1.0           # mm round a starved plane pad where no new via may go


def starved_thermals(board, pcbnew, workdir, project=None):
    """[(net, (x0, y0, x1, y1) mm)] of plane pads whose thermal relief KiCad's DRC finds starved (spokes cut by
    other nets' via antipads): the board is saved to the work directory and checked with kicad-cli."""
    import subprocess
    from build_pcb import KICAD_CLI
    path = workdir / "thermal-check.kicad_pcb"
    report = workdir / "thermal-check.json"
    pcbnew.SaveBoard(str(path), board, True)
    if project is not None:                      # the project's rules, under the copy's name
        path.with_suffix(".kicad_pro").write_bytes(Path(project).read_bytes())
    report.unlink(missing_ok=True)               # never read an earlier round's report
    proc = subprocess.run([KICAD_CLI, "pcb", "drc", "--format", "json", "-o", str(report), str(path)],
                          capture_output=True, text=True, check=False)
    if proc.returncode != 0 or not report.exists():
        raise SystemExit(f"starved_thermals: kicad-cli pcb drc failed (exit {proc.returncode}):\n"
                         f"{proc.stdout}\n{proc.stderr}")
    out = []
    for v in json.loads(report.read_text(encoding="utf-8"))["violations"]:
        if v["type"] != "starved_thermal":
            continue
        for item in v["items"]:
            if item["description"].startswith("PTH pad") or item["description"].startswith("Pad"):
                x, y = item["pos"]["x"], item["pos"]["y"]
                net = item["description"].split("[")[1].split("]")[0] if "[" in item["description"] else ""
                out.append((net, (x - 1.0, y - 1.0, x + 1.0, y + 1.0)))
    return out


def remove_routed(board):
    """Take the router's copper (every unlocked track and via) off the board."""
    for item in [t for t in board.GetTracks() if not t.IsLocked()]:
        board.Remove(item)
        REMOVED_TRACKS.append(item)


def routed_from_board(board, pcbnew):
    """The router's copper on a routed board (every unlocked track and via) as grid copper per net, and the board
    without it.  Raises if a track is off the router's grid."""
    import grid_route
    step = round(grid_route.STEP * 1e6)
    layers = {board.GetLayerID(name): k for k, name in enumerate(grid_route.ROUTE_LAYERS)}
    out = {}

    def ij(point):
        if point.x % step or point.y % step:
            raise SystemExit(f"--from-board: copper off the {grid_route.STEP} mm grid at {point.x}, {point.y}")
        return (point.x // step, point.y // step)
    for item in board.GetTracks():
        if item.IsLocked():
            continue
        rec = out.setdefault(item.GetNetname(), {"segs": [], "vias": []})
        if item.Type() == pcbnew.PCB_VIA_T:
            rec["vias"].append(ij(item.GetPosition()))
        else:
            rec["segs"].append((layers[item.GetLayer()], ij(item.GetStart()), ij(item.GetEnd())))
    remove_routed(board)
    return out


def close_vias(router, net):
    """Pairs of the net's vias whose drills are closer than the hole-to-hole rule."""
    rec = router.routed.get(net, {"vias": []})
    own = sorted(set(map(tuple, rec["vias"])))
    fixed = [router.ij(x, y) for x, y in router.fixed_vias.get(net, [])]
    limit = (VIA_DRILL + HOLE_TO_HOLE) / router_step()
    return [(a, b) for k, a in enumerate(own) for b in own[k + 1:] + fixed
            if math.hypot(a[0] - b[0], a[1] - b[1]) < limit]


def router_step():
    import grid_route
    return grid_route.STEP


def router_from_board(board, pcbnew, ram):
    """A router holding a routed board's copper (the board left without it, see routed_from_board): the frozen
    stages' nets frozen, the rest routed.  Returns (router, plans, order, frozen)."""
    import grid_route
    copper = routed_from_board(board, pcbnew)
    router = grid_route.Router(board, net_rules(ram), default_rule=(TRACK_WIDTH, CLEARANCE),
                               via=(VIA_DIAMETER, VIA_DRILL), hole_to_hole=HOLE_TO_HOLE,
                               edge_clearance=EDGE_CLEARANCE, corner_radius=CORNER_RADIUS)
    forbid_hole_rings(router)
    plan_stages, plans = stages(board, router, ram)
    order = [n for _, nets, _ in plan_stages for n in nets]
    frozen = [n for _, nets, fz in plan_stages if fz for n in nets]
    for net in frozen:
        if net in copper:
            router.add_routed(net, copper[net]["segs"], copper[net]["vias"])
    grid_route.freeze(router, frozen)
    for net in sorted(copper):
        if net not in frozen:
            router.add_routed(net, copper[net]["segs"], copper[net]["vias"])
    return router, plans, order, frozen


def drc_unconnected(path, workdir):
    """{net: unconnected items} from KiCad's DRC of a saved board (zones refilled)."""
    import re
    counts = drc_counts(path, workdir)
    if "failed" in counts:
        raise SystemExit(f"DRC of {path}: {counts['failed']}")
    out = {}
    for item in json.loads((workdir / "drc.json").read_text(encoding="utf-8")).get("unconnected_items", []):
        m = re.search(r"\[([^\]]+)\]", item["items"][0]["description"])
        if m:
            out[m.group(1)] = out.get(m.group(1), 0) + 1
    return dict(sorted(out.items()))


CHECKPOINT = "checkpoint.kicad_pcb"


def checkpoint(board, pcbnew, router, workdir, left):
    """Write the board with the router's copper as it is now to workdir/CHECKPOINT, atomically (a temporary file,
    then a rename), with checkpoint.json beside it ({"open": {net: connections}, "copper_sha256"}): a stopped or
    crashed --close run resumes with --from-board --close on it.  The board is left as it was (no router copper);
    no zone is refilled (--close refills before its DRC).  Returns the path."""
    import hashlib
    write_routed(board, router)
    workdir = Path(workdir)
    tmp = workdir / "checkpoint.tmp.kicad_pcb"
    save(board, pcbnew, tmp)
    copper = checkpoint_copper(board)
    remove_routed(board)
    project = workdir / Path(CHECKPOINT).with_suffix(".kicad_pro").name
    for src in sorted(workdir.glob("*.kicad_pro")):
        if src.name != project.name:
            project.write_bytes(src.read_bytes())
            break
    os.replace(tmp, workdir / CHECKPOINT)
    meta = {"open": dict(sorted(left.items())), "open_total": sum(left.values()),
            "copper_sha256": hashlib.sha256(json.dumps(copper).encode()).hexdigest()}
    tmp_meta = workdir / "checkpoint.json.tmp"
    tmp_meta.write_text(json.dumps(meta, indent=1), encoding="utf-8")
    os.replace(tmp_meta, workdir / "checkpoint.json")
    print(f"checkpoint: {meta['open_total']} open, {workdir / CHECKPOINT}", flush=True)
    return workdir / CHECKPOINT


def checkpoint_copper(board):
    """The board's unlocked copper, sorted: [("via", net, x, y)] and [("track", net, layer, ends, width)] in nm."""
    out = []
    for t in board.GetTracks():
        if t.IsLocked():
            continue
        if t.GetClass() == "PCB_VIA":
            out.append(["via", t.GetNetname(), t.GetPosition().x, t.GetPosition().y])
        else:
            ends = sorted([[t.GetStart().x, t.GetStart().y], [t.GetEnd().x, t.GetEnd().y]])
            out.append(["track", t.GetNetname(), t.GetLayerName(), ends, t.GetWidth()])
    return sorted(out)


def close_board(board, pcbnew, args, ram, summary):
    """--from-board --close (task 5R11): last-mile rip-up (grid_route.last_mile, its settings from --params) on the
    connections KiCad's DRC finds open on a board this script routed, then straightening; the cleanup tail follows
    as after a full run.  The board's own DRC is taken before anything changes."""
    import grid_route
    t0 = time.time()
    left = drc_unconnected(args.board, args.workdir)
    summary["failing_before"] = left
    print(f"close: {sum(left.values())} open on {len(left)} nets: {left}", flush=True)
    router, plans, order, frozen = router_from_board(board, pcbnew, ram)
    fixed_left = {n: v for n, v in left.items() if n in frozen or n not in plans}
    lm = grid_route.last_mile(router, plans, order, {n: v for n, v in left.items() if n not in frozen and n in plans},
                              frozen, on_gain=lambda now: checkpoint(board, pcbnew, router, args.workdir,
                                                                     {**fixed_left, **now}))
    failing = {n: v for n, v in left.items() if n in frozen or n not in plans}
    failing.update(lm["left"])
    summary["phases"].append({"name": "close_last_mile", "failing_after": sum(failing.values()),
                              "kept": [r for r in lm["rows"] if r[5]], "tries": len(lm["rows"]),
                              "seconds": round(time.time() - t0, 1)})
    print(f"close: {summary['phases'][-1]}", flush=True)
    for _ in range(4):
        if not grid_route.straighten(router):
            break
    summary["failing"] = dict(sorted(failing.items()))
    return router, plans, order


def repair_board(board, pcbnew, args, ram, summary):
    """--from-board: re-route the nets of a routed board that break a rule the router now keeps (same-net vias
    too close), then the cleanup tail as after a full run."""
    import grid_route
    router, plans, order, frozen = router_from_board(board, pcbnew, ram)
    bad = sorted((n for n in router.routed if close_vias(router, n)), key=lambda n: order.index(n))
    summary["repaired_nets"] = bad
    print(f"from board: nets with same-net vias too close: {bad}", flush=True)
    router.rip(bad)
    failing = [n for n in bad if grid_route.route_net(router, plans[n])["failed"]]
    rip = grid_route.negotiate(router, plans, order, failing, iterations=8) if failing else {"left": {}}
    summary["failing"] = dict(rip["left"])
    for _ in range(4):
        if not grid_route.straighten(router):
            break
    return router, plans, order


def check_fanouts(board, pcbnew, args, summary):
    """After routing and a refill: stop if a fan-out no longer reaches its plane or via."""
    gaps = fanout_gaps(board, pcbnew)
    summary["fanout_gaps"] = gaps
    if gaps:
        write_summary(args.workdir, board, summary)
        pcbnew.SaveBoard(str(args.workdir / "failed.kicad_pcb"), board, True)    # for a look, never the result
        raise SystemExit(f"FAILED ATTEMPT: routing cut fan-outs: {gaps}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--board", type=Path, default=BOARD_FILE)
    parser.add_argument("--workdir", type=Path, default=CACHE / "route")
    parser.add_argument("--fanout-only", action="store_true")
    parser.add_argument("--from-board", action="store_true",
                        help="repair a board this script routed: re-route the nets with same-net vias too close, "
                             "then straighten, refill, repair planes and save")
    parser.add_argument("--close", action="store_true",
                        help="with --from-board: last-mile rip-up on the connections DRC finds open instead of the "
                             "via repair (settings from --params), then the same cleanup; dangling fan-out copper "
                             "goes too")
    parser.add_argument("--from-stages", type=Path,
                        help="skip the routing stages: start rip-up from a stages.json an earlier run wrote")
    parser.add_argument("--from-negotiated", type=Path,
                        help="with --from-stages: skip negotiation too, from the negotiated.json an earlier run wrote")
    parser.add_argument("--continue-negotiation", action="store_true",
                        help="with --from-negotiated: negotiate further from that copper before the later steps")
    parser.add_argument("--refill-only", action="store_true",
                        help="refill the zones of an already routed board and save")
    parser.add_argument("--via-cost", type=float,
                        help="try-out: grid_route.VIA_COST (mm-equivalent per via) for this run")
    parser.add_argument("--keep-complete", action="store_true",
                        help="try-out: grid_route.KEEP_COMPLETE for this run")
    parser.add_argument("--params", type=Path,
                        help="JSON {grid_route setting: value} for this run (see grid_route.apply_params)")
    parser.add_argument("--result", type=Path,
                        help="write a JSON result: unrouted, vias, trackgeom counts, KiCad DRC (zones refilled), "
                             "copper hash, failing nets, time")
    argv_used = sys.argv[1:] if argv is None else list(argv)
    args = parser.parse_args(argv)
    import grid_route
    if args.via_cost is not None:
        grid_route.VIA_COST = args.via_cost
    if args.keep_complete:
        grid_route.KEEP_COMPLETE = True
    params = grid_route.apply_params(json.loads(args.params.read_text(encoding="utf-8"))) if args.params else {}
    started = time.time()
    prov = provenance(args.board, params, argv_used)          # before anything is written to the board file
    if args.close and not args.from_board:
        raise SystemExit("--close needs --from-board")
    if args.continue_negotiation:
        # checked before any routing: a resume that would run no round is refused, not found out hours later
        if not (args.from_negotiated and args.from_stages):
            raise SystemExit("--continue-negotiation needs --from-stages and --from-negotiated")
        state = json.loads(Path(args.from_negotiated).read_text(encoding="utf-8")).get("checkpoint", {}).get("state")
        if not state:
            raise SystemExit(f"{args.from_negotiated} has no negotiation state to resume (older code)")
        print(f"continue negotiation: {grid_route.continue_rounds(state)} more rounds after {state['it']}",
              flush=True)

    import pcbnew
    seed_uuids(pcbnew, args.board.read_bytes())

    args.workdir.mkdir(parents=True, exist_ok=True)
    project = args.board.with_suffix(".kicad_pro")
    loaded = pcbnew.LoadBoard(str(args.board))
    if loaded.GetCopperLayerCount() != COPPER_LAYERS:
        raise SystemExit(f"{args.board} has {loaded.GetCopperLayerCount()} copper layers, "
                         f"not {COPPER_LAYERS}: rebuild it with build_pcb.py")
    ram = ram_nets(loaded)
    if set_net_classes(project, ram):
        # KiCad reads a project file once per process, at the first load, and
        # its zone filler keeps what it read.  Start again so it sees the classes.
        print("net classes written to the project; restarting", flush=True)
        os.execv(sys.executable, [sys.executable, str(Path(__file__).resolve()), *argv_used])
    if args.refill_only:
        board = pcbnew.LoadBoard(str(args.board))
        fill_zones(board, pcbnew)
        save(board, pcbnew, args.board)
        write_summary(args.workdir, board, {"refill_only": True})
        return
    if args.from_board:
        board = pcbnew.LoadBoard(str(args.board))
        summary = {"from_board": str(args.board), "unrouted_before": unrouted_count(board), "phases": [],
                   "params": params, "close": args.close, "provenance": prov}
        router, plans, order = (close_board if args.close else repair_board)(board, pcbnew, args, ram, summary)
        repair_planes(board, pcbnew, args, router, plans, order, summary)
        router.close()
        check_fanouts(board, pcbnew, args, summary)
        # --close: a fan-out via the routing left joined on one layer only goes too, with its stub (d41: five
        # +3V3 vias, KiCad's via_dangling)
        dangling, undone = guarded(board, pcbnew, drop_dangling_locked if args.close else drop_dangling_tracks)
        summary["dangling_dropped"], summary["dangling_undone"] = dangling, undone
        fill_zones(board, pcbnew)
        save(board, pcbnew, args.board)
        write_summary(args.workdir, board, summary)
        if args.result:
            write_result(args.result, args.board, args.workdir, summary, started)
        return
    first = []
    for attempt in range(FANOUT_ATTEMPTS):
        board = pcbnew.LoadBoard(str(args.board))
        if len(board.GetTracks()):
            raise SystemExit("board already has tracks: rebuild it with build_pcb.py first")
        done, failed = fan_out(board, pcbnew, first)
        print(f"fan-out {attempt + 1}: {done} done, {len(failed)} failed: {failed}", flush=True)
        if not failed:
            break
        first = list(dict.fromkeys(failed + first))
    else:
        raise SystemExit("fan-out incomplete")
    add_planes(board, pcbnew)
    fill_zones(board, pcbnew)
    gaps = plane_gaps(board, pcbnew)
    if gaps:
        raise SystemExit(f"plane pads left unconnected by the fan-out: {gaps}")
    if args.fanout_only:
        save(board, pcbnew, args.board)
        print(f"unrouted after fan-out: {unrouted_count(board)}")
        return
    summary = {"fanout_pads": done, "unrouted_after_fanout": unrouted_count(board), "phases": [],
               "via_cost": grid_route.VIA_COST, "keep_complete": grid_route.KEEP_COMPLETE, "params": params,
               "provenance": prov}
    router, plans, order = route_board(board, pcbnew, args, ram, summary)
    repair_planes(board, pcbnew, args, router, plans, order, summary)
    router.close()
    check_fanouts(board, pcbnew, args, summary)
    dangling, undone = guarded(board, pcbnew, drop_dangling_tracks)
    summary["dangling_dropped"] = dangling
    summary["dangling_undone"] = undone
    fill_zones(board, pcbnew)
    save(board, pcbnew, args.board)
    write_summary(args.workdir, board, summary)
    if args.result:
        write_result(args.result, args.board, args.workdir, summary, started)


def drc_counts(path, workdir):
    """KiCad's DRC of a saved board with the zones refilled (kicad-cli, on a copy beside it): {"errors": {type:
    count}, "warnings": {type: count}, "unconnected": n}."""
    import subprocess
    from collections import Counter
    from build_pcb import KICAD_CLI
    copy = workdir / "drc-check.kicad_pcb"
    copy.write_bytes(Path(path).read_bytes())
    project = Path(path).with_suffix(".kicad_pro")
    if project.exists():
        copy.with_suffix(".kicad_pro").write_bytes(project.read_bytes())
    report = workdir / "drc.json"
    report.unlink(missing_ok=True)
    proc = subprocess.run([KICAD_CLI, "pcb", "drc", "--refill-zones", "--format", "json", "-o", str(report),
                           str(copy)], capture_output=True, text=True, check=False)
    if not report.exists():
        return {"failed": f"kicad-cli exit {proc.returncode}: {proc.stderr[-500:]}"}
    data = json.loads(report.read_text(encoding="utf-8"))
    viol = data.get("violations", [])
    return {"errors": dict(sorted(Counter(v["type"] for v in viol if v["severity"] == "error").items())),
            "warnings": dict(sorted(Counter(v["type"] for v in viol if v["severity"] != "error").items())),
            "unconnected": len(data.get("unconnected_items", []))}


def write_result(path, board_path, workdir, summary, started):
    """The run's result as JSON (--result): what an agent or the owner compares runs by."""
    import pcbnew
    import geom_report
    board = pcbnew.LoadBoard(str(board_path))
    digest, items = geom_report.copper_hash(board)
    result = {"board": str(board_path), "params": summary.get("params", {}), "unrouted": unrouted_count(board),
              "vias": summary.get("vias"), "segments": summary.get("segments"),
              "trackgeom": summary.get("geometry", {}), "drc": drc_counts(board_path, workdir),
              "copper_hash": digest, "copper_items": items, "failing": summary.get("failing", {}),
              "provenance": summary.get("provenance", {}),
              "phases": [{k: v for k, v in ph.items() if k not in ("kept", "history")} for ph in summary["phases"]],
              "seconds": round(time.time() - started, 1)}
    Path(path).write_text(json.dumps(result, indent=1), encoding="utf-8")
    print(f"result: {json.dumps({k: result[k] for k in ('unrouted', 'vias', 'drc', 'copper_hash')})}", flush=True)


REMOVED_TRACKS = []           # removed items kept alive for the process (see drop_dangling_tracks)


def drop_dangling_locked(board, pcbnew):
    """drop_dangling_tracks with locked copper too (fan-out stubs and vias); run it through `guarded`."""
    return drop_dangling_tracks(board, pcbnew, locked=True)


def drop_dangling_tracks(board, pcbnew, locked=False):
    """Remove unlocked dangling tracks and vias, repeatedly; returns how many.

    Copper that leads nowhere (a stub a straightening or rip-up left) goes.  Dangling is KiCad's own judgement, from the board's
    connectivity: a track with an end joined to nothing (a T-junction onto
    the middle of a same-net track counts as joined), a via joined on fewer
    than two layers.  Locked copper (fan-out, clocks) is never touched.  Run
    it through `guarded`, which undoes it if a connection is lost.
    """
    layers = list(board.GetEnabledLayers().CuStack())
    dropped = 0
    while True:
        board.BuildConnectivity()
        conn = board.GetConnectivity()
        loose = []
        for item in board.GetTracks():
            if item.IsLocked() and not locked:
                continue
            if item.Type() == pcbnew.PCB_TRACE_T:
                if conn.TestTrackEndpointDangling(item, False):
                    loose.append(item)
            elif item.Type() == pcbnew.PCB_VIA_T:
                if sum(1 for layer in layers if conn.IsConnectedOnLayer(item, layer)) < 2:
                    loose.append(item)
        if not loose:
            return dropped
        for item in loose:
            board.Remove(item)
            REMOVED_TRACKS.append(item)        # Python must not free it: the board still points at it
        dropped += len(loose)


def guarded(board, pcbnew, step):
    """Run `step(board, pcbnew)`; undo every track change it made if the board
    then has more unrouted connections than before.  Returns (its result,
    True if undone)."""
    def snapshot():
        return {item.m_Uuid.AsString(): item for item in board.GetTracks()}

    before_items = snapshot()
    geometry = {key: ((item.GetStart().x, item.GetStart().y), (item.GetEnd().x, item.GetEnd().y))
                for key, item in before_items.items()}
    before = unrouted_count(board)
    result = step(board, pcbnew)
    if unrouted_count(board) <= before:
        return result, False
    after_items = snapshot()
    for key, item in after_items.items():
        if key not in before_items:
            board.Remove(item)
            REMOVED_TRACKS.append(item)
    for key, item in before_items.items():
        if key not in after_items:
            board.Add(item)
        start, end = geometry[key]
        item.SetStart(pcbnew.VECTOR2I(*start))
        item.SetEnd(pcbnew.VECTOR2I(*end))
    if unrouted_count(board) != before:
        raise SystemExit(f"could not undo {step.__name__}")
    print(f"{step.__name__} lost connections: undone", flush=True)
    return result, True


def segment_gap(a, b):
    """Least distance between two segments ((x0, y0), (x1, y1)), by sampling `a`."""
    (ax, ay), (bx, by) = a
    length = math.hypot(bx - ax, by - ay)
    steps = max(1, int(length / 0.25))
    (cx, cy), (dx, dy) = b
    run = (dx - cx) ** 2 + (dy - cy) ** 2
    best = math.inf
    for step in range(steps + 1):
        x, y = ax + (bx - ax) * step / steps, ay + (by - ay) * step / steps
        t = 0.0 if run == 0 else max(0.0, min(1.0, ((x - cx) * (dx - cx)
                                                    + (y - cy) * (dy - cy)) / run))
        best = min(best, math.hypot(x - cx - t * (dx - cx), y - cy - t * (dy - cy)))
    return best


def critical_metrics(board, ram):
    """Routed length per critical net, and same-layer clock-to-analog spacing."""
    import pcbnew
    mm = pcbnew.ToMM
    length, wires = {}, {}
    for track in board.GetTracks():
        if track.Type() == pcbnew.PCB_VIA_T:
            continue
        net = track.GetNetname()
        length[net] = length.get(net, 0.0) + mm(track.GetLength())
        start, end = track.GetStart(), track.GetEnd()
        wires.setdefault(net, []).append((track.GetLayer(), (
            (mm(start.x), mm(start.y)), (mm(end.x), mm(end.y)))))
    ram_lengths = sorted(length.get(net, 0.0) for net in ram)
    spacing = math.inf
    for clock in ALL_CLOCK_NETS:
        for layer, seg in wires.get(clock, []):
            for analog in ANALOG_NETS:
                for other_layer, other in wires.get(analog, []):
                    if layer == other_layer:
                        spacing = min(spacing, segment_gap(seg, other))
    return {
        "clock_mm": {net: round(length.get(net, 0.0), 1) for net in ALL_CLOCK_NETS},
        "ram_nets": len(ram),
        "ram_longest_mm": round(ram_lengths[-1], 1) if ram_lengths else 0.0,
        "ram_mean_mm": round(sum(ram_lengths) / len(ram_lengths), 1) if ram_lengths else 0.0,
        "clock_to_analog_mm": None if spacing == math.inf else round(spacing, 2),
    }


def write_summary(workdir, board, summary):
    import pcbnew
    import geom_report
    import trackgeom
    tracks = list(board.GetTracks())
    if tracks:
        segments, vias, report = geom_report.report(board)
        summary["geometry"] = trackgeom.counts(report)
        (workdir / "geometry.json").write_text(json.dumps(
            {"report": report, "per_net": trackgeom.per_net(segments, vias)}, indent=1), encoding="utf-8")
    summary["vias"] = sum(1 for t in tracks if t.Type() == pcbnew.PCB_VIA_T)
    summary["segments"] = len(tracks) - summary["vias"]
    summary["unrouted"] = unrouted_count(board)
    summary["critical"] = critical_metrics(board, ram_nets(board))
    (workdir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary), flush=True)


if __name__ == "__main__":
    main()
