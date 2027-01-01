#!/usr/bin/env python3
"""Check a finished JLCPCB package (Gerber zip, BOM, CPL) without the code that made it.

    python3 check_fab.py gerbers.zip bom.csv cpl.csv [--pcb board.kicad_pcb] [--layers N] [--json out.json] [--seen LCSC=DEG ...]

Plain Python, reads only. Everything about the copper, the outline and the holes is read from the zip; pad names and pin
numbers come from the X2 attributes (%TO.P) KiCad writes in the outer copper files. The board file, if given, is read
as text and is only compared against.

Checked:
- one copper file per layer, L1..Ln, and mask, paste, silkscreen, outline and drill files present
- the outline: every corner joins exactly two lines, size of the bounding box
- drill counts per size; with --pcb equal to the board's vias and pad holes, size by size
- BOM and CPL name the same parts, once each, and each LCSC code is on one BOM line only
- with --pcb: no part marked dnp, exclude_from_bom or exclude_from_pos_files is in either file
- each CPL position is the middle of the part's pads in the Gerber, and its layer is the side those pads are on
- each CPL rotation gives, with the JLC zero orientation in ZERO, the pin 1 -> pin 2 direction found in the Gerber, and
  the pins count counter-clockwise from the top (not mirrored)

ZERO is the convention of the community rotation tables. It is not JLC's own library: the placement preview at order
time has the last word. --seen C12345=0 puts what the preview showed for one LCSC code (direction of pin 1 -> pin 2 at
CPL rotation 0) before ZERO. Packages not in ZERO, with more than two pads, are reported as "no convention".
"""
import argparse
import collections
import csv
import io
import json
import math
import re
import sys
import zipfile

# footprint name -> direction of pin 1 -> pin 2 (degrees, counter-clockwise, seen from the part's own top) at CPL rotation 0
ZERO = [(r"TSSOP-", 0.0), (r"SOIC-", 0.0), (r"TSOP-", 0.0), (r"SOT-23", 90.0), (r"[RCL]_\d{4}_", 0.0), (r"LED_\d{4}_", 0.0)]


def read(path):
    with open(path, newline="") as f:
        return f.read()


def gerber(text):
    """(attributes, flashes [(ref, pin, x, y)], draws [(x0, y0, x1, y1)]) in mm, y up."""
    fn = re.search(r"%TF\.FileFunction,([^*]+)\*%", text)
    fmt = re.search(r"%FSLAX\d(\d)Y\d(\d)\*%", text)
    if not fmt or "%MOMM*%" not in text:
        raise ValueError("not an absolute, metric Gerber")
    sx, sy = 10.0 ** int(fmt.group(1)), 10.0 ** int(fmt.group(2))
    x = y = 0.0
    pin, flashes, draws, region = None, [], [], False
    for line in text.splitlines():
        m = re.match(r"%TO\.P,([^,*]+),([^,*]+)", line)
        if m:
            pin = (m.group(1), m.group(2))
        elif line.startswith("%TD") and (line == "%TD*%" or line.startswith("%TD.P")):
            pin = None
        elif line in ("G36*", "G37*"):
            region = line == "G36*"
        else:
            m = re.match(r"(?:G0[123])?(?:X(-?\d+))?(?:Y(-?\d+))?(?:I-?\d+)?(?:J-?\d+)?D0([123])\*$", line)
            if m:
                nx = float(m.group(1)) / sx if m.group(1) else x
                ny = float(m.group(2)) / sy if m.group(2) else y
                if m.group(3) == "3" and pin:
                    flashes.append((*pin, nx, ny))
                elif m.group(3) == "1" and not region:
                    draws.append((x, y, nx, ny))
                x, y = nx, ny
    return fn.group(1) if fn else "", flashes, draws


def drill(text):
    """Counter {(size, slot?): hits} of an Excellon file."""
    size, tool, hits = {}, None, collections.Counter()
    for line in text.splitlines():
        m = re.match(r"T(\d+)C([\d.]+)", line)
        if m:
            size[m.group(1)] = float(m.group(2))
        elif re.match(r"T\d+$", line):
            tool = line[1:]
        elif re.match(r"X-?[\d.]+Y-?[\d.]+", line):
            hits[(size[tool], "G85" in line)] += 1
    return hits


def blocks(text, head):
    """The top-level s-expressions '(head ...' that start on their own line with one tab."""
    for part in re.split(r"\n\t(?=\()", text)[1:]:
        if re.match(r"\(" + head + r"\b", part):
            yield part


def board(text):
    """({ref: attributes}, Counter of plated holes, Counter of unplated holes) of a .kicad_pcb"""
    attrs, pth, npth = {}, collections.Counter(), collections.Counter()
    for v in blocks(text, "via"):
        pth[(float(re.search(r"\(drill ([\d.]+)", v).group(1)), False)] += 1
    for f in blocks(text, "footprint"):
        a = re.search(r"\n\t\t\(attr ([^)]*)\)", f)
        attrs[re.search(r'\(property "Reference" "([^"]*)"', f).group(1)] = a.group(1).split() if a else []
        for p in re.split(r"\n\t\t(?=\()", f):
            m = re.match(r'\(pad "[^"]*" (thru_hole|np_thru_hole)\b', p)
            if m:
                d = re.search(r"\(drill (oval )?([\d.]+)(?: ([\d.]+))?", p)
                slot = bool(d.group(1)) and d.group(3) not in (None, d.group(2))
                key = (min(float(d.group(2)), float(d.group(3) or d.group(2))), slot)
                (pth if m.group(1) == "thru_hole" else npth)[key] += 1
    return attrs, pth, npth


def angle(a, b):
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) % 360


def check(zip_path, bom_path, cpl_path, pcb=None, layers=None, seen_at=None):
    bad, info = [], {}
    with zipfile.ZipFile(zip_path) as z:
        files = {n: z.read(n).decode("ascii") for n in z.namelist() if not n.endswith("/")}
    copper, kinds, pads, holes = {}, collections.Counter(), {}, {"PTH": collections.Counter(), "NPTH": collections.Counter()}
    for name, text in files.items():
        if name.lower().endswith(".drl"):
            holes["NPTH" if "NonPlated" in text or "NPTH" in name else "PTH"] += drill(text)
            continue
        if not text.startswith("%TF") and "%FSLA" not in text:
            continue
        fn, flashes, draws = gerber(text)
        m = re.match(r"Copper,L(\d+),(Top|Inr|Bot)", fn)
        if m:
            if int(m.group(1)) in copper:
                bad.append("two files for copper layer L" + m.group(1))
            copper[int(m.group(1))] = name
            if m.group(2) != "Inr":
                for ref, pin, x, y in flashes:
                    pads.setdefault((ref, m.group(2)), []).append((pin, x, y))
        else:
            kinds[fn.split(",N")[0].split(",P")[0]] += 1
        if fn.startswith("Profile"):
            ends = collections.Counter((round(x, 3), round(y, 3)) for x0, y0, x1, y1 in draws
                                       for x, y in ((x0, y0), (x1, y1)))
            open_ends = [p for p, n in ends.items() if n != 2]
            if open_ends or not draws:
                bad.append("outline is not closed at %s" % open_ends)
            xs, ys = [p[0] for p in ends], [p[1] for p in ends]
            info["outline_mm"] = [round(max(xs) - min(xs), 3), round(max(ys) - min(ys), 3)]
            info["outline_corners"] = len(ends)
    info["copper_layers"] = [copper[k] for k in sorted(copper)]
    if sorted(copper) != list(range(1, len(copper) + 1)) or (layers and layers != len(copper)):
        bad.append("copper layers %s, expected %s" % (sorted(copper), layers or "L1..Ln"))
    for want in ("Soldermask,Top", "Soldermask,Bot", "Legend,Top", "Legend,Bot", "Paste,Top", "Paste,Bot", "Profile"):
        if kinds[want] != 1:
            bad.append("%d files for %s" % (kinds[want], want))
    info["holes"] = {k: {("%.3f" % s) + (" slot" if o else ""): n for (s, o), n in sorted(v.items())} for k, v in holes.items()}

    rows = list(csv.DictReader(io.StringIO(read(bom_path))))
    refs = [r.strip() for row in rows for r in row["Designator"].split(",")]
    package = {r.strip(): row["Footprint"] for row in rows for r in row["Designator"].split(",")}
    cpl = list(csv.DictReader(io.StringIO(read(cpl_path))))
    names = [r["Designator"] for r in cpl]
    for what, seq in (("BOM part", refs), ("CPL part", names), ("LCSC code", [r["LCSC"] for r in rows])):
        bad += ["%s %s is there %d times" % (what, k, n) for k, n in collections.Counter(seq).items() if n > 1]
    bad += ["in the BOM or the CPL only: " + r for r in sorted(set(refs) ^ set(names))]
    bad += ["no LCSC code: %s" % r["Designator"] for r in rows if not re.fullmatch(r"C\d+", r["LCSC"])]
    if pcb:
        attrs, pth, npth = board(read(pcb))
        for ref in sorted(set(refs) | set(names)):
            no = {"dnp", "exclude_from_bom", "exclude_from_pos_files"} & set(attrs.get(ref, ["dnp"]))
            if no:
                bad.append("%s must not be assembled (%s)" % (ref, ", ".join(sorted(no))))
        for k, want in (("PTH", pth), ("NPTH", npth)):
            if holes[k] != want:
                bad.append("%s holes %s, board %s" % (k, dict(holes[k]), dict(want)))

    codes = {d.strip(): r.get("LCSC") or r.get("LCSC Part #") or r.get("LCSC Part Number") for r in rows for d in r["Designator"].split(",")}
    parts, worst = [], 0.0
    for r in cpl:
        ref, x, y, rot = r["Designator"], float(r["Mid X"]), float(r["Mid Y"]), float(r["Rotation"])
        side = {"Top": "Top", "Bottom": "Bot"}[r["Layer"]]
        p = pads.get((ref, side))
        if not p:
            bad.append("%s: no pads on %s" % (ref, r["Layer"]))
            continue
        cx, cy = ((max(q[i] for q in p) + min(q[i] for q in p)) / 2 for i in (1, 2))
        off = math.hypot(cx - x, cy - y)
        worst = max(worst, off)
        if off > 0.05:
            bad.append("%s: CPL is %.3f mm from the middle of its pads" % (ref, off))
        at = {pin: (px, py) for pin, px, py in p}
        if "1" not in at or "2" not in at:
            info.setdefault("no_pins_1_and_2", []).append(ref)       # one-pad parts, BGAs: check in the preview
            continue
        seen = angle(at["1"], at["2"])
        zero = (seen_at or {}).get(codes.get(ref))
        zero = zero if zero is not None else next((d for pat, d in ZERO if re.match(pat, package.get(ref, ""))), None)
        verdict = "no convention"
        if side == "Bot":
            seen = (180 - seen) % 360
        if zero is not None:
            miss = abs((rot + zero - seen + 180) % 360 - 180)
            verdict = "ok" if miss < 0.1 else "WRONG by %.0f" % miss
            if miss >= 0.1:
                bad.append("%s: rotation %.1f does not give the pin 1 -> 2 direction %.1f" % (ref, rot, seen))
        if len(at) > 2 and zero is not None:              # box headers count in a zigzag
            cross = (at["2"][0] - at["1"][0]) * (cy - at["1"][1]) - (at["2"][1] - at["1"][1]) * (cx - at["1"][0])
            if (cross > 0) != (side == "Top"):
                bad.append(ref + ": pins do not count counter-clockwise (mirrored)")
        parts.append({"ref": ref, "package": package.get(ref), "layer": r["Layer"], "rotation": rot, "pads": len(p),
                      "pin1": [round(v, 3) for v in at["1"]],
                      "pin1_from_centre": [round(at["1"][0] - cx, 3), round(at["1"][1] - cy, 3)],
                      "pin1_to_pin2_deg": round(seen, 1), "verdict": verdict})
    info.update(parts=len(cpl), bom_lines=len(rows), worst_position_error_mm=round(worst, 4), placements=parts)
    return bad, info


def main(argv=None):
    a = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    for n in ("gerbers", "bom", "cpl"):
        a.add_argument(n)
    a.add_argument("--pcb")
    a.add_argument("--layers", type=int)
    a.add_argument("--json")
    a.add_argument("--seen", action="append", default=[], metavar="LCSC=DEG")
    o = a.parse_args(argv)
    bad, info = check(o.gerbers, o.bom, o.cpl, o.pcb, o.layers, {k: float(v) for k, v in (t.split("=") for t in o.seen)})
    if o.json:
        with open(o.json, "w") as f:
            json.dump({"bad": bad, **info}, f, indent=1)
    print("copper %d layers, outline %s mm, %d corners, holes %s" % (len(info["copper_layers"]), info.get("outline_mm"),
                                                                   info.get("outline_corners", 0), info["holes"]))
    print("%d parts on %d BOM lines, largest position error %.4f mm" % (info["parts"], info["bom_lines"],
                                                                       info["worst_position_error_mm"]))
    for p in info["placements"]:
        if p["pads"] > 2 or p["package"].startswith(("LED", "D_")):
            print("  %-5s %-32s %-6s rot %5.1f  pin 1 at (%+.2f, %+.2f) from the centre, x right, y up: %s"
                  % (p["ref"], p["package"], p["layer"], p["rotation"], *p["pin1_from_centre"], p["verdict"]))
    if info.get("no_pins_1_and_2"):
        print("no pins 1 and 2, rotation not checked:", " ".join(info["no_pins_1_and_2"]))
    for b in bad:
        print("BAD:", b)
    print("FAIL" if bad else "PASS")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
