"""kicad_board.py: tracks, vias, pads and courtyards out of a .kicad_pcb, in plain Python (no KiCad needed).

It parses the s-expressions, so an extra field such as (locked yes) or (net 5) instead of (net "GND") cannot hide a track.
"""
import math
import re

TOK = re.compile(r'"(?:[^"\\]|\\.)*"|[()]|[^\s()]+')


def parse(text):
    stack, cur = [], []
    for m in TOK.finditer(text):
        t = m.group(0)
        if t == '(':
            stack.append(cur); cur = []
        elif t == ')':
            done = cur; cur = stack.pop(); cur.append(done)
        else:
            cur.append(t[1:-1] if t[0] == '"' else t)
    return cur[0]


def kids(n, *names): return [c for c in n if isinstance(c, list) and c and c[0] in names]
def kid(n, name): return next(iter(kids(n, name)), None)
def nums(n): return [float(x) for x in n[1:] if isinstance(x, str) and re.fullmatch(r'-?\d*\.?\d+(?:e-?\d+)?', x)]


def rot(p, deg):
    """a footprint-frame point turned as KiCad does it: counter-clockwise, y down"""
    a = math.radians(deg)
    return (p[0] * math.cos(a) + p[1] * math.sin(a), -p[0] * math.sin(a) + p[1] * math.cos(a))


def load(path):
    """{"tracks", "vias", "arcs", "parts"}, sorted by place so results never depend on file order (KiCad's UUIDs are random)"""
    with open(path, encoding='utf-8') as f: root = parse(f.read())
    names = {n[1]: n[2] for n in kids(root, 'net') if len(n) > 2}
    def net(x):
        n = kid(x, 'net')
        if not n: return ''
        return n[2] if len(n) > 2 else names.get(n[1], n[1])
    tracks = [dict(start=nums(kid(s, 'start'))[:2], end=nums(kid(s, 'end'))[:2], width=nums(kid(s, 'width'))[0],
                   layer=kid(s, 'layer')[1], net=net(s)) for s in kids(root, 'segment')]
    arcs = [dict(pos=nums(kid(s, 'start'))[:2], layer=kid(s, 'layer')[1], net=net(s)) for s in kids(root, 'arc')]
    vias = [dict(pos=nums(kid(v, 'at'))[:2], d=nums(kid(v, 'size'))[0], net=net(v)) for v in kids(root, 'via')]
    tracks.sort(key=lambda t: (t['net'], t['layer'], sorted([t['start'], t['end']])))
    vias.sort(key=lambda v: (v['net'], v['pos']))
    parts = []
    for f in kids(root, 'footprint', 'module'):
        fx, fy, fr = (nums(kid(f, 'at')) + [0.0])[:3]
        def place(p, fx=fx, fy=fy, fr=fr): q = rot(p, fr); return (fx + q[0], fy + q[1])
        ref = next((p[2] for p in kids(f, 'property', 'fp_text') if p[1] in ('Reference', 'reference')), '?')
        pads = []
        for p in kids(f, 'pad'):
            pa = (nums(kid(p, 'at')) + [0.0])[:3]; size = (nums(kid(p, 'size')) * 2)[:2]; rr = kid(p, 'roundrect_rratio')
            r = {'circle': 0.5, 'oval': 0.5, 'roundrect': float(rr[1]) if rr else 0.25}.get(p[3], 0.0) * min(size)
            off = kid(kid(p, 'drill') or [], 'offset'); at = place(pa[:2])
            if off: d = rot(nums(off), pa[2]); at = (at[0] + d[0], at[1] + d[1])
            pads.append(dict(ref=ref, num=p[1], at=at, rot=pa[2], size=size, r=r, net=net(p),
                             chamfer=(kid(p, 'chamfer') or [''])[1:], cut=float((kid(p, 'chamfer_ratio') or [0, 0])[1]) * min(size), layers=(kid(p, 'layers') or [''])[1:]))
            for g in (kid(p, 'primitives') or [])[1:]:          # custom pads: each filled polygon's outline
                if g[0] == 'gr_poly':
                    q = [rot(nums(x), pa[2]) for x in kids(kid(g, 'pts'), 'xy')]
                    pads.append(dict(pads[-1], poly=[(at[0] + x, at[1] + y) for x, y in q]))
        pts = []
        for g in kids(f, 'fp_line', 'fp_rect', 'fp_poly', 'fp_circle', 'fp_arc'):
            if not (kid(g, 'layer') and kid(g, 'layer')[1].endswith('.CrtYd')): continue
            if g[0] == 'fp_circle':
                c, e = nums(kid(g, 'center')), nums(kid(g, 'end')); R = math.dist(c, e)
                pts += [(c[0] + i * R, c[1] + j * R) for i in (-1, 1) for j in (-1, 1)]
            elif g[0] == 'fp_poly':
                pts += [tuple(nums(x)) for x in kids(kid(g, 'pts'), 'xy')]
            else:
                P = [nums(kid(g, k)) for k in ('start', 'mid', 'end') if kid(g, k)]; pts += [tuple(p) for p in P]
                if g[0] == 'fp_rect': pts += [(P[0][0], P[1][1]), (P[1][0], P[0][1])]
        q = [place(p) for p in pts]
        box = (min(p[0] for p in q), min(p[1] for p in q), max(p[0] for p in q), max(p[1] for p in q)) if q else None
        parts.append(dict(ref=ref, side=kid(f, 'layer')[1], at=(fx, fy), pads=pads, box=box))
    allpads = {}
    for f in parts:
        for p in f['pads']: allpads.setdefault(p['net'], []).append(p)
    for t in tracks:
        for k in ('start', 'end'):
            t[k + '_in_pad'] = any(in_pad(p, t['layer'], t[k]) for p in allpads.get(t['net'], ()))
    return dict(tracks=tracks, vias=vias, arcs=arcs, parts=parts)


def in_pad(pad, layer, p, tol=0.001):
    """p is on the pad's copper on this layer (rounded and chamfered corners respected; a trapezoid counts as its rectangle)"""
    if not any(l in (layer, '*.Cu') or l == 'F&B.Cu' and layer in ('F.Cu', 'B.Cu') for l in pad['layers']): return False
    if 'poly' in pad:
        c, P = False, pad['poly']
        for a, b in zip(P, P[1:] + P[:1]):
            if (a[1] > p[1]) != (b[1] > p[1]) and p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0]: c = not c
        return c
    x, y = rot((p[0] - pad['at'][0], p[1] - pad['at'][1]), -pad['rot'])
    if ('top_' if y < 0 else 'bottom_') + ('left' if x < 0 else 'right') in pad['chamfer']:
        gx, gy = pad['size'][0] / 2 - abs(x), pad['size'][1] / 2 - abs(y)
        return min(gx, gy) >= -tol and gx + gy >= pad['cut'] - tol
    dx, dy = abs(x) - (pad['size'][0] / 2 - pad['r']), abs(y) - (pad['size'][1] / 2 - pad['r'])
    return math.hypot(max(dx, 0), max(dy, 0)) + min(max(dx, dy), 0) <= pad['r'] + tol
