#!/usr/bin/env python3
"""lengthen_corners.py <board.kicad_pcb> <out.kicad_pcb>: fixes compact 90s by growing the middle segment to 0.502 mm.

Run with KiCad's Python. Both outer segments stay on their own lines. Each round is checked with KiCad's DRC (zones refilled);
corners near a new error are put back, until DRC is no worse than it was. The input board is never written, and <out> is only
written when that holds. What it prints as left must be redrawn by hand (SKILL.md section 5).
"""
import collections
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pcbnew
import trackgeom as TG

LEG, MIN = 0.502, 0.5
KCLI = shutil.which('kicad-cli') or '/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli'
XY = lambda v: (v.x / 1e6, v.y / 1e6)
V = lambda p: pcbnew.VECTOR2I(round(p[0] * 1e6), round(p[1] * 1e6))


def lengthen(b, skip):
    """(done, left): lists of (net, layer, (x, y)), the corner's place before the change"""
    pads = collections.defaultdict(list)
    for f in b.GetFootprints():
        for p in f.Pads(): pads[p.GetNetname()].append(p)
    items = sorted((t for t in b.GetTracks() if t.GetClass() == 'PCB_TRACK'),          # by place: file order follows random UUIDs
                   key=lambda t: (t.GetNetname(), t.GetLayerName(), *sorted([XY(t.GetStart()), XY(t.GetEnd())])))
    hit = lambda t, q: any(p.IsOnLayer(t.GetLayer()) and p.HitTest(q) for p in pads[t.GetNetname()])
    tr = [dict(start=XY(t.GetStart()), end=XY(t.GetEnd()), width=t.GetWidth() / 1e6, net=t.GetNetname(), layer=t.GetLayerName(),
               start_in_pad=hit(t, t.GetStart()), end_in_pad=hit(t, t.GetEnd())) for t in items]
    vias = [dict(pos=XY(v.GetPosition()), net=v.GetNetname(), d=v.GetWidth(pcbnew.F_Cu) / 1e6) for v in b.GetTracks() if v.GetClass() == 'PCB_VIA']
    done, left = [], []
    for c in TG.build_chains(tr, vias)[0]:
        segs = c['segs']; n = len(segs)
        pt = [tr[i]['start'] if f else tr[i]['end'] for i, f in segs]; i, f = segs[-1]; pt.append(tr[i]['end'] if f else tr[i]['start'])
        vec = lambda k: (pt[k + 1][0] - pt[k][0], pt[k + 1][1] - pt[k][1])
        turn = lambda k: TG.signed_turn(vec(k - 1), vec(k)) if 0 < k < n else 0.0
        moved = set()
        for k in range(1, n - 1):
            s, t, L = turn(k), turn(k + 1), math.dist(pt[k], pt[k + 1])
            if abs(abs(s) - 45) > 1 or abs(abs(t) - 45) > 1 or s * t < 0 or L >= MIN - 1e-4: continue
            tag = (c['net'], c['layer'], (round(pt[k][0], 3), round(pt[k][1], 3)))
            u, w = vec(k - 1), vec(k + 1); lu, lw = math.hypot(*u), math.hypot(*w); g = (LEG - L) / math.sqrt(2)
            room = lambda length, other: length - g >= (MIN if abs(other) > 0.5 else 0.02)      # do not shorten a neighbour into a new fault
            if tag in skip or not room(lu, turn(k - 1)) or not room(lw, turn(k + 2)): left.append(tag); continue
            pt[k] = (pt[k][0] - u[0] / lu * g, pt[k][1] - u[1] / lu * g); pt[k + 1] = (pt[k + 1][0] + w[0] / lw * g, pt[k + 1][1] + w[1] / lw * g)
            moved |= {k - 1, k, k + 1}; done.append(tag)
        for k in moved:
            i, f = segs[k]; p, q = (pt[k], pt[k + 1]) if f else (pt[k + 1], pt[k]); items[i].SetStart(V(p)); items[i].SetEnd(V(q))
    return done, left


def drc(board):
    out = board + '.drc.json'
    r = subprocess.run([KCLI, 'pcb', 'drc', '--refill-zones', '--severity-all', '--format', 'json', '-o', out, board], capture_output=True, text=True)
    if not os.path.exists(out): sys.exit('DRC did not run:\n' + r.stderr[-500:])
    d = json.load(open(out)); os.remove(out)
    errs = [v for v in d['violations'] if v['severity'] == 'error'] + d['unconnected_items']
    return collections.Counter((v['type'], tuple(sorted(i['uuid'] for i in v['items']))) for v in errs), errs


def main():
    if len(sys.argv) != 3: sys.exit(__doc__)
    src, out = map(os.path.abspath, sys.argv[1:])
    if src == out: sys.exit('write to a new file, not over the input')
    with tempfile.TemporaryDirectory() as tmp:
        stem = os.path.splitext(os.path.basename(src))[0]; work = os.path.join(tmp, stem + '.kicad_pcb')
        def project():                                                     # the rules DRC needs; SaveBoard rewrites .kicad_pro
            for e in ('.kicad_pro', '.kicad_dru'):
                f = os.path.splitext(src)[0] + e
                if os.path.exists(f): shutil.copy(f, os.path.join(tmp, stem + e))
        shutil.copy(src, work); project(); base, _ = drc(work); skip = set()
        for rnd in range(25):
            shutil.copy(src, work); project(); b = pcbnew.LoadBoard(work); done, left = lengthen(b, skip)
            pcbnew.SaveBoard(work, b); project(); now, errs = drc(work)
            new = [v for v in errs if now[(v['type'], tuple(sorted(i['uuid'] for i in v['items'])))] > base[(v['type'], tuple(sorted(i['uuid'] for i in v['items'])))]]
            print('round %d: %d lengthened, %d left, %d new DRC errors' % (rnd + 1, len(done), len(left), len(new)))
            if not new: break
            near = set()                                                   # per error, the one changed corner nearest to it
            for v in new:
                at = [(i['pos']['x'], i['pos']['y']) for i in v['items']]; text = ' '.join(i['description'] for i in v['items'])
                own = [t for t in done if '[%s]' % t[0] in text] or done
                if own: near.add(min(own, key=lambda t: min(math.dist(t[2], p) for p in at)))
            if not near: sys.exit('new DRC errors that no corner explains; nothing written')
            skip |= near
        else: sys.exit('no clean result after 25 rounds; nothing written')
        b = pcbnew.LoadBoard(work); pcbnew.ZONE_FILLER(b).Fill(b.Zones()); pcbnew.SaveBoard(work, b); shutil.copy(work, out)
    for net, layer, p in left: print('left for a redraw: %s %s (%.3f, %.3f)' % (net, layer, *p))
    print('wrote %s: %d corners lengthened, %d left' % (out, len(done), len(left)))


if __name__ == '__main__':
    main()
