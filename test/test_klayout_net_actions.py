#!/usr/bin/env python3
"""Headless tests for bin/klayout_net_actions.py, the logic behind the
right-click Route / Delete routing entries (canvas: hanan_net_context_menu.lym;
Nets panel: hanan_net_panel.lym)."""
import json
import os
import sys
import tempfile
import unittest

import klayout.db as db
import klayout.lay as lay

HERE = os.path.dirname(os.path.abspath(__file__))
ROUTER = os.path.join(HERE, "..", "hanan_router")
sys.path.insert(0, os.path.join(HERE, "..", "bin"))
import klayout_autocomplete as ka  # noqa: E402
import klayout_net_actions as na  # noqa: E402

LAYERS = {"Abstraction": [
    {"Layer": "M1", "GdsLayerNo": 68, "GdsDatatype": {"Draw": 20, "Pin": 5, "Label": 5, "Blockage": 6},
     "Direction": "H", "Pitch": 340, "Width": 140},
    {"Layer": "V1", "GdsLayerNo": 68, "GdsDatatype": {"Draw": 44}, "Stack": ["M1", "M2"],
     "WidthX": 150, "WidthY": 150, "SpaceX": 170, "SpaceY": 170,
     "VencA_L": 65, "VencA_H": 65, "VencP_L": 90, "VencP_H": 90},
    {"Layer": "M2", "GdsLayerNo": 69, "GdsDatatype": {"Draw": 20, "Pin": 5, "Label": 5, "Blockage": 6},
     "Direction": "V", "Pitch": 460, "Width": 140},
    {"Layer": "V2", "GdsLayerNo": 69, "GdsDatatype": {"Draw": 44}, "Stack": ["M2", "M3"],
     "WidthX": 200, "WidthY": 200, "SpaceX": 200, "SpaceY": 200,
     "VencA_L": 70, "VencA_H": 70, "VencP_L": 0, "VencP_H": 4},
    {"Layer": "M3", "GdsLayerNo": 70, "GdsDatatype": {"Draw": 20, "Pin": 5, "Label": 5, "Blockage": 6},
     "Direction": "H", "Pitch": 680, "Width": 300},
]}


def build(tmp):
    """N1: two labelled M1 pads 20 um apart (broken, 2 fragments); the first
    pad is inside a child cell DEV placed at (0, 0) with a (5000, 0) shift,
    as a device pin is. N2: one labelled M1 bar (connected). A tagged M2
    stub of N1 touching nothing labelled. One unlabelled M1 bar."""
    ly = db.Layout()
    ly.dbu = 0.001
    top = ly.create_cell("TOP")
    dev = ly.create_cell("DEV")
    m1, m1l, m2 = ly.layer(68, 20), ly.layer(68, 5), ly.layer(69, 20)
    dev.shapes(m1).insert(db.Box(0, 0, 1000, 1000))
    top.insert(db.CellInstArray(dev.cell_index(), db.Trans(db.Vector(5000, 0))))
    top.shapes(m1l).insert(db.Text("N1", 5500, 500))
    top.shapes(m1).insert(db.Box(25000, 0, 26000, 1000))
    top.shapes(m1l).insert(db.Text("N1", 25500, 500))
    top.shapes(m1).insert(db.Box(0, 8000, 6000, 8300))                  # N2, connected
    top.shapes(m1l).insert(db.Text("N2", 100, 8150))
    top.shapes(m2).insert(db.Box(40000, 0, 40200, 3000)).set_property(ka.ROUTE_NET_PROP, "N1")
    top.shapes(m1).insert(db.Box(0, 15000, 2000, 15300))                # unlabelled
    gds = os.path.join(tmp, "fx.gds")
    ly.write(gds)
    lj = os.path.join(tmp, "layers.json")
    with open(lj, "w") as f:
        json.dump(LAYERS, f)
    return gds, lj


def load(gds):
    ly = db.Layout()
    ly.read(gds)
    return ly, ly.top_cell()


def shape_at(cell, layer, box):
    return next(s for s in cell.shapes(layer).each() if s.bbox() == box)


class Selection(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.gds, self.lj = build(self.tmp.name)

    def test_tagged_shape_names_its_net_without_a_label(self):
        ly, top = load(self.gds)
        stub = shape_at(top, ly.layer(69, 20), db.Box(40000, 0, 40200, 3000))
        self.assertEqual(na.nets_of_selection(ly, top, self.lj, [(stub, db.ICplxTrans())]), (["N1"], 0))

    def test_child_cell_shape_is_resolved_in_top_coordinates(self):
        ly, top = load(self.gds)
        dev = ly.cell("DEV")
        pad = shape_at(dev, ly.layer(68, 20), db.Box(0, 0, 1000, 1000))
        shift = db.ICplxTrans(db.Trans(db.Vector(5000, 0)))
        self.assertEqual(na.nets_of_selection(ly, top, self.lj, [(pad, shift)]), (["N1"], 0))
        # without the shift the probe lands on empty space
        self.assertEqual(na.nets_of_selection(ly, top, self.lj, [(pad, db.ICplxTrans())]), ([], 1))

    def test_instances_skipped_unlabelled_counted(self):
        v = lay.LayoutView()
        v.load_layout(self.gds, True)
        L = v.active_cellview().layout()
        T = L.top_cell()
        m1 = L.layer(68, 20)
        paths = []
        for box in (db.Box(0, 8000, 6000, 8300), db.Box(0, 15000, 2000, 15300)):   # N2, unlabelled
            o = lay.ObjectInstPath()
            o.cv_index, o.top, o.layer = 0, T.cell_index(), m1
            o.shape = shape_at(T, m1, box)
            paths.append(o)
        inst = lay.ObjectInstPath()
        inst.cv_index, inst.top = 0, T.cell_index()
        inst.append_path(db.InstElement.new(next(T.each_inst())))
        paths.append(inst)
        v.object_selection = paths
        picks = na.picks_from_view(v, 0)
        self.assertEqual(len(picks), 2)                      # the instance is not a pick
        self.assertEqual(na.nets_of_selection(L, T, self.lj, picks), (["N2"], 1))

    def test_other_cellviews_are_ignored(self):
        v = lay.LayoutView()
        v.load_layout(self.gds, True)
        T = v.active_cellview().layout().top_cell()
        m1 = v.active_cellview().layout().layer(68, 20)
        o = lay.ObjectInstPath()
        o.cv_index, o.top, o.layer = 0, T.cell_index(), m1
        o.shape = shape_at(T, m1, db.Box(0, 8000, 6000, 8300))
        v.object_selection = [o]
        self.assertEqual(na.picks_from_view(v, 1), [])


class DeleteRouting(unittest.TestCase):
    def test_removes_only_tagged_shapes_of_those_nets(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        gds, _lj = build(tmp.name)
        ly, top = load(gds)
        m1 = ly.layer(68, 20)
        top.shapes(m1).insert(db.Box(0, 9000, 1000, 9300)).set_property(ka.ROUTE_NET_PROP, "N2")
        before = top.shapes(m1).size()
        self.assertEqual(na.delete_routing(ly, top, ["N1"]), {"N1": 1})
        self.assertEqual(top.shapes(m1).size(), before)       # N2's wire and drawn metal stay
        self.assertEqual(na.delete_routing(ly, top, ["N1", "N2"]), {"N1": 0, "N2": 1})

    def test_delete_summary_names_nets_with_nothing_to_remove(self):
        self.assertEqual(na.delete_summary({"A": 3, "B": 0}),
                         "Deleted 3 routed shape(s) of A, B; none on B "
                         "(only router-made wires carry a net tag)")
        self.assertEqual(na.delete_summary({"A": 2}), "Deleted 2 routed shape(s) of A")


class Route(unittest.TestCase):
    def test_route_summary(self):
        text, ok = na.route_summary({"A": {"status": "completed"},
                                     "B": {"status": "already_connected"},
                                     "C": {"status": "still_broken"}})
        self.assertEqual(text, "1 net(s) routed; already connected: B; not completed: C (still_broken)")
        self.assertFalse(ok)
        self.assertEqual(na.route_summary({"A": {"status": "completed"}}), ("1 net(s) routed", True))

    @unittest.skipUnless(os.access(ROUTER, os.X_OK), "hanan_router not built")
    def test_route_skips_connected_and_unknown_nets(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        gds, lj = build(tmp.name)
        ly, top = load(gds)
        res = na.route_nets(ly, top, lj, ["N1", "N2", "NOPE"], ROUTER)
        self.assertEqual(res["N2"]["status"], "already_connected")
        self.assertEqual(res["NOPE"]["status"], "not_found")
        self.assertEqual(res["N1"]["status"], "completed", res["N1"])
        metals, labels, vias, _d, _w = ka.load_layers(lj)
        self.assertEqual(len(ka.net_islands(ly, top, metals, labels, vias, "N1")[0]), 1)
        # what was painted is tagged, so Delete routing takes it out again
        self.assertGreater(na.delete_routing(ly, top, ["N1"])["N1"], 1)


if __name__ == "__main__":
    unittest.main()


class ReviewFindings(unittest.TestCase):
    """The final review's findings: a pick resolves on its own layer from its
    own polygon, a right-click only opens the menu over the selection, routing
    leaves no debug corridor, and a failing action is reported."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.gds, self.lj = build(self.tmp.name)
        self.ly, self.top = load(self.gds)
        self.m1, self.m2 = self.ly.layer(68, 20), self.ly.layer(69, 20)

    def test_pin_under_a_crossing_wire_resolves_to_its_own_net(self):
        # another net's M2 wire runs over N1's right pad (no via): selecting the
        # M1 pad must still name N1, not the net on the metal above it
        self.top.shapes(self.m2).insert(db.Box(24000, 200, 30000, 800))
        self.top.shapes(self.ly.layer(69, 5)).insert(db.Text("N3", 29000, 500))
        pad = shape_at(self.top, self.m1, db.Box(25000, 0, 26000, 1000))
        self.assertEqual(na.nets_of_selection(self.ly, self.top, self.lj, [(pad, db.ICplxTrans())]), (["N1"], 0))

    def test_shape_whose_bbox_centre_is_off_the_shape_resolves(self):
        # an L whose bbox centre (2000, 2000) is empty space
        l_shape = self.top.shapes(self.m1).insert(db.Polygon([
            db.Point(0, 20000), db.Point(4000, 20000), db.Point(4000, 20300),
            db.Point(300, 20300), db.Point(300, 24000), db.Point(0, 24000)]).moved(0, -20000 + 30000))
        self.top.shapes(self.ly.layer(68, 5)).insert(db.Text("NL", 3800, 30150))
        self.assertEqual(na.nets_of_selection(self.ly, self.top, self.lj, [(l_shape, db.ICplxTrans())]),
                         (["NL"], 0))

    def test_label_text_pick_names_its_net(self):
        text = next(s for s in self.top.shapes(self.ly.layer(68, 5)).each() if s.text_string == "N2")
        self.assertEqual(na.nets_of_selection(self.ly, self.top, self.lj, [(text, db.ICplxTrans())]), (["N2"], 0))

    def test_click_opens_the_menu_only_over_the_selection(self):
        pad = shape_at(self.top, self.m1, db.Box(25000, 0, 26000, 1000))
        picks = [(pad, db.ICplxTrans())]
        self.assertTrue(na.click_on_selection(picks, 25500, 500, tol=50))
        self.assertTrue(na.click_on_selection(picks, 26030, 500, tol=50))      # within tolerance
        self.assertFalse(na.click_on_selection(picks, 40000, 40000, tol=50))   # elsewhere: KLayout recentres
        self.assertFalse(na.click_on_selection([], 25500, 500, tol=50))

    @unittest.skipUnless(os.access(ROUTER, os.X_OK), "hanan_router not built")
    def test_route_leaves_no_debug_corridor(self):
        na.route_nets(self.ly, self.top, self.lj, ["N1"], ROUTER)
        self.assertEqual(self.top.shapes(self.ly.layer(999, 0)).size(), 0)

    def test_a_failing_action_is_reported_not_raised(self):
        def boom(*a, **k):
            raise RuntimeError("router output unreadable")
        orig = ka.complete_nets_on_layout
        ka.complete_nets_on_layout = boom
        self.addCleanup(setattr, ka, "complete_nets_on_layout", orig)
        result, text, ok = na.run_action(self.ly, self.top, "route", ["N1"], ROUTER, self.lj)
        self.assertIsNone(result)
        self.assertFalse(ok)
        self.assertIn("router output unreadable", text)
        result, text, ok = na.run_action(self.ly, self.top, "delete", ["N1"], ROUTER, self.lj)
        self.assertEqual(result, {"N1": 1})
        self.assertTrue(ok)
