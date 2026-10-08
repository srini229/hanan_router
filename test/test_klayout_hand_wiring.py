#!/usr/bin/env python3
"""tag_hand_wiring: untagged hand-drawn metal/via in the top cell gets the
net it reaches (property 101) and origin "hand" (property 102)."""
import os
import sys
import tempfile
import unittest

import klayout.db as db

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "bin"))
import klayout_autocomplete as ka  # noqa: E402
from test_klayout_net_actions import build, load, shape_at  # noqa: E402


class HandWiring(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.gds, self.lj = build(self.tmp.name)
        self.ly, self.top = load(self.gds)
        self.m1 = self.ly.layer(68, 20)
        self.m2 = self.ly.layer(69, 20)

    def add(self, li, box):
        self.top.shapes(li).insert(box)
        return box

    def test_a_hand_shape_on_one_net_is_tagged(self):
        box = self.add(self.m1, db.Box(5000, 8000, 5400, 8300))   # overlaps N2's bar
        out = ka.tag_hand_wiring(self.ly, self.top, self.lj)
        s = shape_at(self.top, self.m1, box)
        self.assertEqual(s.property(ka.ROUTE_NET_PROP), "N2")
        self.assertEqual(s.property(ka.PROP_ORIGIN), "hand")
        self.assertEqual(out["shorts"], [])

    def test_router_shapes_keep_their_tags_and_get_no_origin(self):
        ka.tag_hand_wiring(self.ly, self.top, self.lj)
        stub = shape_at(self.top, self.m2, db.Box(40000, 0, 40200, 3000))
        self.assertEqual(stub.property(ka.ROUTE_NET_PROP), "N1")
        self.assertIsNone(stub.property(ka.PROP_ORIGIN))

    def test_a_hand_shape_touching_two_nets_is_a_short_not_tagged(self):
        box = self.add(self.m1, db.Box(5200, 500, 5400, 8100))    # N1 pad (in DEV) to N2 bar
        out = ka.tag_hand_wiring(self.ly, self.top, self.lj)
        s = shape_at(self.top, self.m1, box)
        self.assertIsNone(s.property(ka.ROUTE_NET_PROP))
        # every shape of the merged island is a short, the fixture's own N2 bar included
        self.assertIn(("M1", box, ["N1", "N2"]), out["shorts"])

    def test_floating_hand_shape_is_left_alone(self):
        out = ka.tag_hand_wiring(self.ly, self.top, self.lj)       # the unlabelled bar
        s = shape_at(self.top, self.m1, db.Box(0, 15000, 2000, 15300))
        self.assertIsNone(s.property(ka.ROUTE_NET_PROP))
        self.assertEqual(out["floating"], 1)

    def test_rip_up_takes_tagged_hand_wiring(self):
        box = self.add(self.m1, db.Box(5000, 8000, 5400, 8300))
        out = ka.tag_hand_wiring(self.ly, self.top, self.lj)
        self.assertEqual(out["tagged"], 3)     # the fixture's own untagged N1 pad and N2 bar too
        self.assertEqual(ka.rip_up_net(self.ly, self.top, "N2"), 2)
        self.assertFalse(any(s.bbox() == box for s in self.top.shapes(self.m1).each()))


if __name__ == "__main__":
    unittest.main()
