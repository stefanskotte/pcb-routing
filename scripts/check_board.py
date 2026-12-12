#!/usr/bin/env python3
"""check_board.py <board.kicad_pcb> [--list N] [--json] [--config FILE] [--pin-ports]

Measures a board against section 1 of the pcb-routing skill. Plain Python, any KiCad board, reads only. It does not replace DRC.

  off45 acute kink hairpin jog compact90 bend90 arc   must be 0
  staircase                                           0 on the critical nets; elsewhere fixed or pinned
  port                                                parts within 3 mm of a listed connector's courtyard: fixed or pinned

Config, optional: pcb-routing.json beside the board (or --config). Every key is optional.
  {"critical": ["SWCLK", "*CLK*"],                    nets where a staircase can never be pinned
   "fixed":   [{"why": "vendor pattern", "layer": "F.Cu", "nets": ["GND"], "box": [x1, y1, x2, y2]}],
                                                      off45, kink, hairpin, jog, compact90 and acute inside it are listed, not failed;
                                                      a bend90 never is
   "pinned":  [{"kind": "staircase", "net": "RDY", "layer": "F.Cu", "pos": [x, y], "why": "..."}],
                                                      staircase, or kink/off45 for a drifted turn of 36-54 degrees
   "ports":   ["J6", "J7"], "port_clearance": 3.0,
   "port_pinned": [{"port": "J6", "part": "R28", "gap": 0.91, "why": "..."}]}
--pin-ports prints port_pinned for the board as it is now, for the owner to accept. A pinned item that is gone fails too.
Exit 0: clean. 1: findings. 2: nothing to measure (no tracks).
"""
import fnmatch
import json
import math
import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import kicad_board
import trackgeom

NEVER = ('bend90', 'compact90', 'jog', 'hairpin', 'acute', 'arc')     # never pinned; only "fixed" copper may hold them


def findings(B):
    r = trackgeom.full_report(B['tracks'], B['vias'])
    out = [dict(kind='arc', **a) for a in B['arcs']]
    out += [dict(x, kind='off45') for x in r['off45']] + [dict(x, kind='acute') for x in r['acute']]
    out += [dict(x, kind='hairpin' if x.get('hairpin') else 'kink') for x in r['kinks']]
    out += [dict(x, kind='bend90') for x in r['bends90']] + [dict(x, kind='staircase') for x in r['staircases']]
    out += [dict(x, kind='jog') for x in r['jogs']]
    for x in r['short_runs']:
        a, b = x['turns']
        if a * b > 0: out.append(dict(x, kind='compact90'))
        elif not any(j['net'] == x['net'] and j['layer'] == x['layer'] and math.dist(j['pos'], x['pos']) < 0.5 for j in r['jogs']):
            out.append(dict(x, kind='jog'))                           # a jog cut in two segments, or not of exactly 45 degrees
    return out


def ports(B, refs, clear):
    P = {p['ref']: p for p in B['parts'] if p['box']}; out = []
    for port in refs:
        if port not in P: sys.exit('port %s is not on the board or has no courtyard' % port)
        a = P[port]['box']
        for ref, p in sorted(P.items()):
            c = p['box']; d = math.hypot(max(a[0] - c[2], c[0] - a[2], 0), max(a[1] - c[3], c[1] - a[3], 0))
            if ref != port and p['side'] == P[port]['side'] and d < clear: out.append(dict(port=port, part=ref, gap=round(d, 2)))
    return out


def check(path, cfg):
    """(tracks, failures, accepted): each failure a dict with kind and text"""
    B = kicad_board.load(path); bad, ok = [], []
    pinned = [dict(x) for x in cfg.get('pinned', [])]
    for x in pinned:
        if x['kind'] in NEVER: bad.append(dict(x, text='may not be pinned'))
        if x['kind'] == 'staircase' and any(fnmatch.fnmatch(x['net'], c) for c in cfg.get('critical', [])):
            bad.append(dict(x, text='staircase on a critical net may not be pinned'))
    for f in findings(B):
        f['text'] = ' '.join('%s=%s' % (k, f[k]) for k in ('turn', 'turns', 'len', 'bends') if k in f)
        area = next((a for a in cfg.get('fixed', []) if f['kind'] != 'bend90' and f['layer'] == a['layer'] and f['net'] in a['nets']
                     and a['box'][0] <= f['pos'][0] <= a['box'][2] and a['box'][1] <= f['pos'][1] <= a['box'][3]), None)
        pin = next((x for x in pinned if not x.get('hit') and all(x[k] == f[k] for k in ('kind', 'net', 'layer'))
                    and math.dist(x['pos'], f['pos']) < 0.05), None)
        if pin: pin['hit'] = True
        drift = f['kind'] != 'kink' or 36 <= abs(f['turn']) <= 54
        if area: ok.append(dict(f, why=area['why']))
        elif pin and f['kind'] not in NEVER and drift: ok.append(dict(f, why=pin['why']))
        else: bad.append(f)
    bad += [dict(x, text='pinned, but gone from the board') for x in pinned if not x.get('hit')]
    want = {(x['port'], x['part']): x for x in cfg.get('port_pinned', [])}
    for g in ports(B, cfg.get('ports', []), cfg.get('port_clearance', 3.0)):
        x = want.pop((g['port'], g['part']), None)
        if x and g['gap'] >= x['gap'] - 0.02: ok.append(dict(kind='port', why=x.get('why', ''), text='%(part)s %(gap).2f mm from %(port)s' % g))
        else: bad.append(dict(kind='port', text='%(part)s is %(gap).2f mm from %(port)s' % g + (', pinned at %.2f' % x['gap'] if x else '')))
    bad += [dict(kind='port', text='%s by %s is pinned, but no longer that close' % (b, a)) for a, b in want]
    return B, bad, ok


def main():
    args = sys.argv[1:]
    if not args or args[0].startswith('-'): sys.exit(__doc__)
    opt = lambda k, d: args[args.index(k) + 1] if k in args else d
    path = args[0]; cpath = opt('--config', os.path.join(os.path.dirname(os.path.abspath(path)), 'pcb-routing.json'))
    if '--config' in args and not os.path.exists(cpath): sys.exit('no config ' + cpath)
    cfg = json.load(open(cpath)) if os.path.exists(cpath) else {}
    if '--pin-ports' in args:
        print(json.dumps(ports(kicad_board.load(path), cfg.get('ports', []), cfg.get('port_clearance', 3.0)), indent=1)); return 0
    B, bad, ok = check(path, cfg); n = {}
    for f in bad: n[f['kind']] = n.get(f['kind'], 0) + 1
    if '--json' in args: print(json.dumps(dict(tracks=len(B['tracks']), vias=len(B['vias']), counts=n, findings=bad, accepted=ok), indent=1))
    else:
        print('%s: %d tracks, %d vias, %d parts; config: %s' % (path, len(B['tracks']), len(B['vias']), len(B['parts']), cpath if cfg else 'none'))
        show = lambda f: print('  %-10s %-6s %-24s %-20s %s' % (f['kind'], f.get('layer', ''), f.get('net', ''), '(%.3f, %.3f)' % tuple(f['pos']) if 'pos' in f else '', f['text']))
        if bad: print('FAIL: ' + ', '.join('%s %d' % x for x in sorted(n.items())))
        for f in bad[:int(opt('--list', 20))]: show(f)
        if ok: print('accepted: %d (fixed copper, pinned items)' % len(ok))
    if not B['tracks']: print('no tracks: nothing to measure'); return 2
    if not bad and '--json' not in args: print('PASS')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
