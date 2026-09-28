#!/usr/bin/env python3
"""Net islands in klayout_autocomplete follow real connectivity: same-layer contact or a via cut.

Shapes on different layers that only overlap in plan view are different conductors. Before this was checked,
every layer was merged into one plane, so on a routed layout one net's "island" swallowed its neighbours, their
metal stopped being obstacles, and the completed net shorted to them.
"""
import json
import os
import sys
import tempfile
import unittest

import klayout.db as db

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'bin'))
import klayout_autocomplete as ka  # noqa: E402

LAYERS = {"Abstraction": [
    {"Layer": "li1", "GdsLayerNo": 67, "GdsDatatype": {"Draw": 20, "Label": 5}, "Width": 170,
     "UnitR": {"Mean": 12800}},
    {"Layer": "M1", "GdsLayerNo": 68, "GdsDatatype": {"Draw": 20, "Label": 5}, "Width": 140,
     "UnitR": {"Mean": 125}},
    {"Layer": "M2", "GdsLayerNo": 69, "GdsDatatype": {"Draw": 20, "Label": 5}, "Width": 140,
     "UnitR": {"Mean": 125}},
    {"Layer": "V0", "GdsLayerNo": 67, "GdsDatatype": {"Draw": 44}, "Stack": ["li1", "M1"]},
    {"Layer": "V1", "GdsLayerNo": 68, "GdsDatatype": {"Draw": 44}, "Stack": ["M1", "M2"]},
]}


def box(cell, layout, spec, x0, y0, x1, y1):
    cell.shapes(layout.layer(*spec)).insert(db.Box(x0, y0, x1, y1))


def label(cell, layout, spec, text, x, y):
    cell.shapes(layout.layer(*spec)).insert(db.Text(text, db.Trans(x, y)))


class IslandConnectivity(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.layers = os.path.join(self.tmp.name, 'layers.json')
        json.dump(LAYERS, open(self.layers, 'w'))
        self.metals, self.labels, self.vias, _, self.widths = ka.load_layers(self.layers)
        self.ly = db.Layout(); self.ly.dbu = 0.001
        self.top = self.ly.create_cell('TOP')

    def tearDown(self):
        self.tmp.cleanup()

    def islands(self, net):
        return ka.net_islands(self.ly, self.top, self.metals, self.labels, self.vias, net)[0]

    def test_crossing_without_via_stays_apart(self):
        # A: horizontal M1; B: vertical M2 crossing it, no cut between them
        box(self.top, self.ly, (68, 20), 0, 0, 4000, 140)
        box(self.top, self.ly, (69, 20), 1930, -2000, 2070, 2000)
        label(self.top, self.ly, (68, 5), 'A', 100, 70)
        label(self.top, self.ly, (69, 5), 'B', 2000, -1900)
        a, b = self.islands('A'), self.islands('B')
        self.assertEqual(len(a), 1); self.assertEqual(len(b), 1)
        self.assertEqual(set(a[0]), {'M1'})
        self.assertEqual(set(b[0]), {'M2'})

    def test_via_joins_layers(self):
        box(self.top, self.ly, (68, 20), 0, 0, 4000, 140)
        box(self.top, self.ly, (69, 20), 1930, -2000, 2070, 2000)
        box(self.top, self.ly, (68, 44), 1925, -5, 2075, 145)
        label(self.top, self.ly, (68, 5), 'A', 100, 70)
        a = self.islands('A')
        self.assertEqual(len(a), 1)
        self.assertEqual(set(a[0]) - {'V1'}, {'M1', 'M2'})

    def test_label_binds_to_its_own_layer(self):
        # an M2 label over an unrelated M1 wire names the M2 wire only
        box(self.top, self.ly, (68, 20), 0, 0, 4000, 140)
        box(self.top, self.ly, (69, 20), 1930, -2000, 2070, 2000)
        label(self.top, self.ly, (69, 5), 'B', 2000, 70)
        b = self.islands('B')
        self.assertEqual(len(b), 1)
        self.assertEqual(set(b[0]), {'M2'})

    def test_two_fragments_of_one_net(self):
        box(self.top, self.ly, (68, 20), 0, 0, 1000, 140)
        box(self.top, self.ly, (68, 20), 3000, 0, 4000, 140)
        label(self.top, self.ly, (68, 5), 'A', 100, 70)
        label(self.top, self.ly, (68, 5), 'A', 3900, 70)
        self.assertEqual(len(self.islands('A')), 2)

    def test_anchor_prefers_a_routing_layer_and_sits_on_metal(self):
        # a device pin: a large li1 strip under a small M1 pad joined by a contact
        box(self.top, self.ly, (67, 20), 0, 0, 3000, 170)
        box(self.top, self.ly, (68, 20), 2600, -50, 2900, 220)
        box(self.top, self.ly, (67, 44), 2665, 0, 2835, 170)
        label(self.top, self.ly, (68, 5), 'D', 2750, 85)
        (isl,) = self.islands('D')
        widths = {n: w / 1000 / self.ly.dbu for n, w in self.widths.items()}
        lname, anchor = ka.island_anchor(isl, widths)
        self.assertEqual(lname, 'M1')
        self.assertFalse((isl['M1'] & db.Region(anchor)).is_empty())
        self.assertTrue(db.Region(anchor).inside(isl['M1']).count() == 1)

    def test_pin_macro_carries_the_whole_island(self):
        # an L-shaped M1 pin over li1: the router must see both M1 arms (for same-net spacing), not li1
        box(self.top, self.ly, (67, 20), 0, 0, 3000, 170)
        box(self.top, self.ly, (68, 20), 2600, -50, 2900, 220)
        box(self.top, self.ly, (68, 20), 2600, 220, 2750, 1500)
        box(self.top, self.ly, (67, 44), 2665, 0, 2835, 170)
        label(self.top, self.ly, (68, 5), 'D', 2750, 85)
        isl = self.islands('D')
        _, _, lef = ka.build_router_inputs(self.tmp.name, 'D', isl, {}, self.ly.dbu, 1000,
                                           (0, 0, 4, 4), self.widths)
        text = open(lef).read()
        self.assertNotIn('LAYER li1', text)
        self.assertGreaterEqual(text.count('RECT'), 3)          # the anchor and both arms

    def test_small_same_net_hole_is_filled(self):
        # a net whose metal closes a 0.32 x 0.40 um ring: a hole below the minimum hole area
        for r in ((0, 0, 140, 700), (460, 0, 600, 700), (0, 0, 600, 150), (0, 550, 600, 700)):
            box(self.top, self.ly, (69, 20), *r)
        label(self.top, self.ly, (69, 5), 'N', 70, 350)
        (isl,) = self.islands('N')
        all_by_layer = {n: ka.metal_region(self.ly, self.top, s) for n, s in self.metals.items()}
        draw = {n: s for n, s in self.metals.items()}
        self.assertEqual(ka.fill_small_holes(self.ly, self.top, isl, draw, all_by_layer), 1)
        m2 = ka.metal_region(self.ly, self.top, (69, 20)).merged()
        self.assertEqual(sum(p.holes() for p in m2.each()), 0)

    def test_hole_around_other_metal_is_kept(self):
        for r in ((0, 0, 140, 700), (460, 0, 600, 700), (0, 0, 600, 150), (0, 550, 600, 700)):
            box(self.top, self.ly, (69, 20), *r)
        box(self.top, self.ly, (69, 20), 280, 330, 320, 370)       # another net's shape inside the ring
        label(self.top, self.ly, (69, 5), 'N', 70, 350)
        (isl,) = self.islands('N')
        all_by_layer = {n: ka.metal_region(self.ly, self.top, s) for n, s in self.metals.items()}
        self.assertEqual(ka.fill_small_holes(self.ly, self.top, isl, dict(self.metals), all_by_layer), 0)

    def test_point_lookup_uses_real_islands(self):
        box(self.top, self.ly, (68, 20), 0, 0, 4000, 140)
        box(self.top, self.ly, (69, 20), 1930, -2000, 2070, 2000)
        label(self.top, self.ly, (68, 5), 'A', 100, 70)
        label(self.top, self.ly, (69, 5), 'B', 2000, -1900)
        self.assertEqual(ka.net_name_for_point(self.ly, self.top, self.metals, self.labels, self.vias,
                                               3000, 70), 'A')
        self.assertEqual(ka.net_name_for_point(self.ly, self.top, self.metals, self.labels, self.vias,
                                               2000, 1000), 'B')


if __name__ == '__main__':
    unittest.main()
