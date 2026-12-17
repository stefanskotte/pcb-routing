#!/usr/bin/env python3
"""python3 test_tools.py: the skill's checker on small made-up boards. Run after changing anything in scripts/."""
import json
import os
import sys
import tempfile
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_board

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

if __name__ == '__main__':
    unittest.main()
