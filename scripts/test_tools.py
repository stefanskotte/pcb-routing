#!/usr/bin/env python3
"""python3 test_tools.py: the skill's checker on small made-up boards. Run after changing anything in scripts/."""
import json
import math
import os
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_board
import bga_escape

PADS = '''(footprint "x:J" (layer "F.Cu") (at 50 50) (property "Reference" "J1") (fp_rect (start -2 -2) (end 2 2) (layer "F.CrtYd")))
(footprint "x:R" (layer "F.Cu") (at 54 50) (property "Reference" "R1") (fp_rect (start -1 -1) (end 1 1) (layer "F.CrtYd"))
 (pad "1" smd roundrect (at 0 0 45) (size 2 1) (layers "F.Cu") (roundrect_rratio 0.25) (net "P")))'''


def board(*lines, extra='', locked=''):
    s = ['(kicad_pcb (version 20260206)', PADS, extra]
    for net, pts in lines:
        for a, b in zip(pts, pts[1:]):
            s.append('(segment (start %s %s) (end %s %s) (width 0.15) %s (layer "F.Cu") (net "%s"))' % (*a, *b, locked, net))
    return '\n'.join(s) + ')'


class Tools(unittest.TestCase):
    def kinds(self, text, cfg=None):
        with tempfile.NamedTemporaryFile('w', suffix='.kicad_pcb', delete=False) as f: f.write(text)
        try: return sorted(x['kind'] for x in check_board.check(f.name, cfg or {})[1])
        finally: os.unlink(f.name)

    CLEAN = ('A', [(0, 0), (5, 0), (5.36, .36), (5.36, 5)])
    COMPACT = ('A', [(0, 0), (5, 0), (5.3, .3), (5.3, 5)])
    NINETY = ('A', [(0, 0), (5, 0), (5, 5)])
    JOG = ('A', [(0, 0), (5, 0), (5.2, .2), (9, .2)])
    STAIR = ('A', [(0, 0), (5, 0), (5.5, .5), (6.2, .5), (6.7, 1), (9, 1)])

    def test_clean(self): self.assertEqual(self.kinds(board(self.CLEAN)), [])
    def test_compact90(self): self.assertEqual(self.kinds(board(self.COMPACT)), ['compact90'])
    def test_bend90(self): self.assertEqual(self.kinds(board(self.NINETY)), ['bend90'])
    def test_jog(self): self.assertEqual(self.kinds(board(self.JOG)), ['jog'])
    def test_stair(self): self.assertEqual(self.kinds(board(self.STAIR)), ['staircase'])
    def test_off45(self): self.assertEqual(self.kinds(board(('A', [(0, 0), (5, 1)]))), ['off45'])
    def test_locked_tracks_are_seen(self): self.assertEqual(self.kinds(board(self.COMPACT, locked='(locked yes)')), ['compact90'])
    def test_turn_in_a_pad_is_no_turn(self): self.assertEqual(self.kinds(board(('P', [(50, 45), (54, 45), (54, 50), (59, 50)]))), ['bend90'])
    def test_turn_in_a_vias_ring_is_no_turn(self):
        via = '(via (at 5.1 0.1) (size 0.5) (drill 0.3) (layers "F.Cu" "B.Cu") (net "A"))'
        self.assertEqual(self.kinds(board(self.NINETY, extra=via)), [])
    def test_pin_is_two_way(self):
        pin = dict(kind='staircase', net='A', layer='F.Cu', pos=[5, 0], why='x')
        self.assertEqual(self.kinds(board(self.STAIR), dict(pinned=[pin])), [])
        self.assertEqual(self.kinds(board(self.CLEAN), dict(pinned=[pin])), ['staircase'])
        self.assertIn('staircase', self.kinds(board(self.STAIR), dict(pinned=[pin], critical=['A'])))
    def test_90_and_compact90_cannot_be_pinned(self):
        for line, kind, at in ((self.NINETY, 'bend90', [5, 0]), (self.COMPACT, 'compact90', [5.3, .3])):
            self.assertIn(kind, self.kinds(board(line), dict(pinned=[dict(kind=kind, net='A', layer='F.Cu', pos=at, why='x')])))
    def test_fixed_copper(self):
        area = dict(why='vendor', layer='F.Cu', nets=['A'], box=[0, 0, 10, 10])
        self.assertEqual(self.kinds(board(self.JOG), dict(fixed=[area])), [])
        self.assertEqual(self.kinds(board(self.NINETY), dict(fixed=[area])), ['bend90'])
    def test_ports(self):
        pin = lambda gap: dict(ports=['J1'], port_pinned=[dict(port='J1', part='R1', gap=gap, why='x')])
        self.assertEqual(self.kinds(board(self.CLEAN), dict(ports=['J1'])), ['port'])
        self.assertEqual(self.kinds(board(self.CLEAN), pin(1.0)), [])
        self.assertEqual(self.kinds(board(self.CLEAN), pin(1.5)), ['port'])
        self.assertEqual(self.kinds(board(self.CLEAN), dict(pin(1.0), port_clearance=0.5)), ['port'])
    def test_empty_board_is_not_a_pass(self):
        with tempfile.NamedTemporaryFile('w', suffix='.kicad_pcb', delete=False) as f: f.write(board())
        sys.argv = ['x', f.name]
        self.assertEqual(check_board.main(), 2); os.unlink(f.name)



class LeftoverGrid(unittest.TestCase):
    def report(self):
        def item(x1, y1, x2, y2, net):
            return {'items': [{'description': f'Pad 1 [{net}] of U1', 'pos': {'x': x1, 'y': y1}},
                              {'description': f'Pad 2 [{net}] of U2', 'pos': {'x': x2, 'y': y2}}]}
        return {'unconnected_items': [item(81, 81, 85, 85, 'D9'), item(82, 88, 84, 86, 'D10'),
                                      item(150, 20, 152, 22, 'A1'), {'items': []}]}

    def test_bins_by_midpoint_and_sorts_by_count(self):
        import leftover_grid
        cells = leftover_grid.bin_cells(leftover_grid.leftovers(self.report()), 10)
        self.assertEqual(cells[0], ((80, 80), ['D9', 'D10']))
        self.assertEqual(cells[1], ((150, 20), ['A1']))

    def test_median_airline_per_cell(self):
        import leftover_grid
        rows = leftover_grid.leftovers(self.report(), lengths=True)
        air = leftover_grid.cell_airlines(rows, 10)
        self.assertAlmostEqual(air[(80, 80)], (32 ** 0.5 + 8 ** 0.5) / 2)
        self.assertAlmostEqual(air[(150, 20)], 8 ** 0.5)

    def test_reads_a_json_report(self):
        import leftover_grid
        with tempfile.NamedTemporaryFile('w', suffix='.json', delete=False) as f:
            json.dump(self.report(), f)
        try:
            cells = leftover_grid.main([f.name, '--grid', '5'])
        finally:
            os.unlink(f.name)
        self.assertEqual([c for c, _ in cells], [(80, 80), (80, 85), (150, 20)])

class BusFan(unittest.TestCase):
    def test_planar_45_and_spaced(self):
        import bus_fan
        import math
        xs = [2.54 * i for i in range(20)] + [63.5 + 2.54 * i for i in range(16)]
        ts = [30 + 1.27 * i for i in range(36)]
        lines = bus_fan.fan(xs, ts, 20, 19, 5, 0.6, 0)
        pts = []
        for x, t, l in zip(xs, ts, lines):
            self.assertEqual((l[0], l[-1]), ((x, 20), (t, 0)))
            dirs = [math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) for a, b in zip(l, l[1:])]
            for d, e in zip(dirs, dirs[1:]):
                self.assertAlmostEqual(abs((e - d + 180) % 360 - 180), 45, places=6)
            for a, b in list(zip(l, l[1:]))[1:-1]:
                self.assertGreaterEqual(math.dist(a, b), 0.5)
            pts.append([(a[0] + (b[0] - a[0]) * k / 200, a[1] + (b[1] - a[1]) * k / 200)
                        for a, b in zip(l, l[1:]) for k in range(201)])
        for p, q in zip(pts, pts[1:]):
            self.assertGreater(min(math.dist(a, b) for a in p[::4] for b in q), 0.55)

    def test_refuses_a_crossing(self):
        import bus_fan
        self.assertRaises(ValueError, bus_fan.fan, [0, 1], [1, 0], 9, 8, 1, 0.5, 0)

class CheckFab(unittest.TestCase):
    """A made-up two-layer package with one SOT-23-5 (KiCad rotation 0) and a via; then one fault at a time."""
    PINS = [(-1.1, 0.95), (-1.1, 0), (-1.1, -0.95), (1.1, -0.95), (1.1, 0.95)]
    PCB = ('(kicad_pcb\n\t(footprint "x:SOT-23-5"\n\t\t(property "Reference" "U1")\n\t\t(attr smd%s)\n\t)'
           '\n\t(via\n\t\t(drill 0.3)\n\t)\n)')

    def run_it(self, cpl='U1,10,-20,Top,180', bom='x,U1,SOT-23-5,C1', drop='', hole='X1Y1\n', edge=4, attr='', mirror=1, seen=None):
        import check_fab
        import zipfile
        head = '%%TF.FileFunction,%s*%%\n%%FSLAX46Y46*%%\n%%MOMM*%%\n'
        n = lambda v: '%d' % round(v * 1e6)
        top = ''.join('%%TO.P,U1,%d*%%\nX%sY%sD03*\n' % (i + 1, n(10 + mirror * x), n(-20 + y)) for i, (x, y) in enumerate(self.PINS))
        c = [(0, 0), (30, 0), (30, -30), (0, -30)]
        prof = ''.join('X%sY%sD02*\nX%sY%sD01*\n' % tuple(n(v) for v in (*c[i], *c[(i + 1) % 4])) for i in range(edge))
        z = {'Copper,L1,Top': top, 'Copper,L2,Bot': '', 'Profile,NP': prof, 'Soldermask,Top': '', 'Soldermask,Bot': '',
             'Legend,Top': '', 'Legend,Bot': '', 'Paste,Top': '', 'Paste,Bot': ''}
        with tempfile.TemporaryDirectory() as d:
            p = lambda name: os.path.join(d, name)
            with zipfile.ZipFile(p('g.zip'), 'w') as f:
                for i, (fn, body) in enumerate(z.items()):
                    if fn != drop: f.writestr('%d.gbr' % i, head % fn + body)
                f.writestr('PTH.drl', 'T1C0.3\n%\nT1\n' + hole)
            for name, text in (('b', 'Comment,Designator,Footprint,LCSC\n' + bom), ('c', 'Designator,Mid X,Mid Y,Layer,Rotation\n' + cpl),
                               ('p', self.PCB % attr)):
                with open(p(name), 'w') as f: f.write(text + '\n')
            return check_fab.check(p('g.zip'), p('b'), p('c'), p('p'), 2, seen)[0]

    def test_good(self):
        self.assertEqual(self.run_it(), [])

    def test_what_the_preview_showed_goes_before_the_table(self):
        self.assertEqual(self.run_it(cpl='U1,10,-20,Top,270', seen={'C1': 0.0}), [])
        self.assertNotEqual(self.run_it(seen={'C1': 0.0}), [])
        self.assertEqual(self.run_it(seen={'C2': 0.0}), [])

    def test_each_fault_is_found(self):
        for fault in (dict(cpl='U1,10,-20,Top,90'), dict(cpl='U1,10.2,-20,Top,180'), dict(cpl='U1,10,-20,Bottom,180'),
                      dict(cpl='U2,10,-20,Top,180'), dict(bom='x,U1,SOT-23-5,'), dict(drop='Copper,L2,Bot'), dict(drop='Paste,Bot'),
                      dict(hole=''), dict(edge=3), dict(attr=' dnp'), dict(attr=' exclude_from_pos_files'), dict(mirror=-1)):
            self.assertNotEqual(self.run_it(**fault), [], fault)

class BgaEscape(unittest.TestCase):
    R = dict(pitch=0.8, pad=0.4, via=0.45, w=0.1, c=0.1)

    def leave(self, grid, **k):
        layers, left = bga_escape.plan(grid, **self.R, **k)
        return [len(l) for l in layers], len(left)

    def test_tracks_in_a_gap(self):
        self.assertEqual(bga_escape.tracks(0.8, 0.2, 0.2, 0.1, 0.1), 1)
        self.assertEqual(bga_escape.tracks(1.0, 0.2, 0.2, 0.1, 0.1), 2)
        self.assertEqual(bga_escape.tracks(0.5, 0.2, 0.2, 0.1, 0.1), 0)

    def test_two_rings_leave_on_top(self):
        self.assertEqual(self.leave(['ssss'] * 4), ([16], 0))

    def test_no_gap_only_the_outer_ring_leaves(self):
        layers, left = bga_escape.plan(['ssss'] * 4, 0.5, 0.4, 0.45, 0.1, 0.1)
        self.assertEqual(([len(l) for l in layers], len(left)), ([12, 4], 0))     # the inner four take vias

    def test_via_under_every_ball_costs_layers(self):
        g = ['s' * 16] * 5 + ['sssss' + 'p' * 6 + 'sssss'] * 6 + ['s' * 16] * 5
        fan, every = self.leave(g), self.leave(g, via_every_ball=True)
        self.assertEqual((fan[1], every[1]), (0, 0))
        self.assertLess(len(fan[0]), len(every[0]))
        self.assertEqual(sum(fan[0]), 220)

    def test_power_via_closes_its_cell(self):
        q = ['s' * 8, 'spppppps'] + ['spssssps'] * 4 + ['spppppps', 's' * 8]
        self.assertGreater(self.leave(['s' * 8] * 8)[0][0], 40)
        self.assertEqual(self.leave(q)[0][0], 28 + 4)     # outward vias leave a free middle cross: one track per side

    def test_reads_a_board(self):
        pads = ''.join('(pad "%d" smd circle (at %s %s) (size 0.4 0.4) (layers "F.Cu") (net %d "%s"))' % (i, i % 2 * 0.8, i // 2 * 0.8, i, n)
                       for i, n in enumerate(('GND', 'A', 'B', 'unconnected-(U1-X)')))
        with tempfile.TemporaryDirectory() as d:
            f = os.path.join(d, 'b.kicad_pcb')
            with open(f, 'w') as h:
                h.write('(kicad_pcb (footprint "x" (layer "F.Cu") (at 10 10) (property "Reference" "U1")' + pads + '))')
            self.assertEqual(bga_escape.read_board(f, 'U1', {'GND'}), ['ps', 'sn'])

class PairImpedance(unittest.TestCase):
    def setUp(self):
        try: import diffpair_z
        except ImportError: self.skipTest('numpy is not installed')
        self.d = diffpair_z

    def textbook(self, w, h, er, t):
        """Hammerstad's microstrip formula with the thickness correction, for w >= h."""
        u = w / h + t / h / math.pi * (1 + math.log(2 * h / t)); e = (er + 1) / 2 + (er - 1) / 2 / math.sqrt(1 + 12 / u)
        return 376.73 / math.sqrt(e) / (u + 1.393 + 0.667 * math.log(u + 1.444))

    def test_single_track_agrees_with_the_formula(self):
        for w, h, er, t in ((0.2, 0.1, 4.1, 0.0125), (0.4, 0.2, 4.2, 0.0125), (0.3, 0.1, 3.5, 0.0125)):
            z = self.d.z(w, 0, h, t, er, mask=0, single=True); self.assertLess(abs(z / self.textbook(w, h, er, t) - 1), 0.04, (w, h, er, z))

    def test_a_wide_pair_is_two_single_tracks_and_a_close_one_is_less(self):
        one = self.d.z(0.15, 0, 0.1, 0.035, 4.1, single=True); far = self.d.z(0.15, 1.0, 0.1, 0.035, 4.1); near = self.d.z(0.15, 0.1, 0.1, 0.035, 4.1)
        self.assertLess(abs(far / one / 2 - 1), 0.03); self.assertLess(near, 0.9 * far)


class BusIlp(unittest.TestCase):
    """bus_ilp.py: any pin may take any signal; paths stay legal 45-degree lines."""

    def setUp(self):
        try: import scipy  # noqa: F401
        except ImportError: self.skipTest("needs scipy")

    def test_paths_are_disjoint_and_45_degrees(self):
        import bus_ilp
        src = {(0, 0, 2 * k): "s%d" % k for k in range(4)}
        dst = {(0, 14, 2 * k): "p%d" % k for k in range(5)}
        shut = {(0, 7, j) for j in range(9) if j != 4}          # a wall on the top layer with one gap: the others go below
        out = bus_ilp.route((15, 9), src, dst, shut, limit=30)
        self.assertEqual(set(out), set(src.values()))
        self.assertEqual(len({e for e, _ in out.values()}), 4)
        points = [p for _, path in out.values() for p in path]
        self.assertEqual(len(points), len(set(points)))
        self.assertFalse(set(points) & shut)
        for _, path in out.values():
            last = None
            for a, b in zip(path, path[1:]):
                if a[0] != b[0]:
                    self.assertEqual((a[1] + a[2]) % 2, 0)
                    last = None
                    continue
                d = bus_ilp.DIRS.index((b[1] - a[1], b[2] - a[2]))
                self.assertIn(0 if last is None else (d - last) % 8, (0, 1, 7))
                last = d

    def test_no_answer(self):
        import bus_ilp
        shut = {(l, 3, j) for l in (0, 1) for j in range(5)}
        self.assertEqual(bus_ilp.route((7, 5), {(0, 0, 2): "a"}, {(0, 6, 2): "b"}, shut, limit=10), {})


class StraightenKeepsVias(unittest.TestCase):
    """The reference routers' straightener on a track with vias inside its segments (no board, KiCad or C core needed)."""
    def run_one(self, name):
        import importlib.util
        import types
        from unittest import mock
        code = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'references', 'code')
        spec = importlib.util.spec_from_file_location(name, os.path.join(code, name + '.py')); m = importlib.util.module_from_spec(spec)
        with mock.patch.dict(sys.modules, {'pcbnew': mock.MagicMock()}), mock.patch.object(sys, 'path', [code, *sys.path]): spec.loader.exec_module(m)
        vias = [(90, 0), (200, 10)]
        segs = [(1, (0, 0), (100, 0)), (1, (100, 0), (110, 10)), (1, (110, 10), (300, 10)), (0, (90, -60), (90, 0)), (0, (200, 10), (200, 70))]
        r = types.SimpleNamespace(routed={'N': {'segs': segs, 'vias': vias}}, pads=[], heads={}, fixed_vias={}, g=None, pad_cells=lambda n: [], ij=lambda x, y: (x, y),
                                  net_id=lambda n: 1, rule=lambda n: (.13, .13), reqs=lambda n: (None, None), excess_um=lambda n: 0, core=types.SimpleNamespace(g_seg_free=lambda *a: 1))
        r.rip = lambda nets: [r.routed.pop(n) for n in nets]
        r.add_routed = lambda n, s, v: r.routed.update({n: {'segs': s, 'vias': v}})
        m.straighten(r); got = r.routed['N']['segs']
        for v in vias:
            for k in (0, 1):
                self.assertTrue(any(kk == k and (v in (a, b) or (m._dir(a, v) is not None and m._dir(a, v) == m._dir(v, b))) for kk, a, b in got), (name, v, k, got))

    def test_2layer(self): self.run_one('grid_route_2layer')
    def test_lenice(self): self.run_one('grid_route_lenice')

if __name__ == '__main__':
    unittest.main()
