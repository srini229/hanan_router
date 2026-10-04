#!/usr/bin/env python3
"""Headless tests for the two klayout_autocomplete.py helpers behind the
Arjita Nets panel (klayout/pymacros/hanan_net_panel.lym): trace_nets(),
which runs KLayout's own NetTracer from every label of a net to find the
shapes to highlight, and rip_up_net(), which removes only the wires the
router painted for one net."""
import json
import os
import sys
import tempfile
import unittest

import klayout.db as db

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "bin"))
import klayout_autocomplete as ka  # noqa: E402

LAYERS = {"Abstraction": [
    {"Layer": "M1", "GdsLayerNo": 68, "GdsDatatype": {"Draw": 20, "Pin": 5, "Label": 5, "Blockage": 6},
     "Direction": "H", "Pitch": 340, "Width": 140},
    {"Layer": "V1", "GdsLayerNo": 68, "GdsDatatype": {"Draw": 44}, "Stack": ["M1", "M2"],
     "WidthX": 150, "WidthY": 150, "SpaceX": 170, "SpaceY": 170,
     "VencA_L": 65, "VencA_H": 65, "VencP_L": 90, "VencP_H": 90},
    {"Layer": "M2", "GdsLayerNo": 69, "GdsDatatype": {"Draw": 20, "Pin": 5, "Label": 5, "Blockage": 6},
     "Direction": "V", "Pitch": 460, "Width": 140},
]}


def build(tmp):
    """A: two M1 bars joined through an M2 strap and two V1 cuts, plus a
    second, disconnected M1 fragment also labelled A (2 fragments). The
    first bar sits inside a child cell, as device pins do. B: one M1 bar.
    One unlabelled M1 bar that belongs to nothing."""
    ly = db.Layout()
    ly.dbu = 0.001
    top = ly.create_cell("TOP")
    child = ly.create_cell("DEV")
    m1, v1, m2 = ly.layer(68, 20), ly.layer(68, 44), ly.layer(69, 20)
    lab1 = ly.layer(68, 5)
    child.shapes(m1).insert(db.Box(0, 0, 2000, 300))
    top.insert(db.CellInstArray(child.cell_index(), db.Trans(0, 0)))
    top.shapes(m1).insert(db.Box(0, 3000, 2000, 3300))
    top.shapes(m2).insert(db.Box(800, -100, 1200, 3400))
    top.shapes(v1).insert(db.Box(925, 75, 1075, 225))
    top.shapes(v1).insert(db.Box(925, 3075, 1075, 3225))
    top.shapes(lab1).insert(db.Text("A", 100, 150))
    top.shapes(m1).insert(db.Box(10000, 0, 12000, 300))       # 2nd fragment of A
    top.shapes(lab1).insert(db.Text("A", 10100, 150))
    top.shapes(m1).insert(db.Box(0, 6000, 2000, 6300))        # B
    top.shapes(lab1).insert(db.Text("B", 100, 6150))
    top.shapes(m1).insert(db.Box(0, 9000, 2000, 9300))        # unlabelled
    lj = os.path.join(tmp, "layers.json")
    with open(lj, "w") as f:
        json.dump(LAYERS, f)
    return ly, top, lj


class TraceNets(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.ly, self.top, self.lj = build(self.tmp.name)
        self.nets = ka.trace_nets(self.ly, self.top, self.lj)

    def tearDown(self):
        self.tmp.cleanup()

    def test_lists_every_labelled_net_and_nothing_else(self):
        self.assertEqual(sorted(self.nets), ["A", "B"])

    def test_counts_fragments(self):
        self.assertEqual(self.nets["A"]["fragments"], 2)
        self.assertEqual(self.nets["B"]["fragments"], 1)

    def test_traces_through_vias_and_into_child_cells(self):
        """A's first fragment = child-cell M1 bar + V1 + M2 + V1 + top M1
        bar; with the 2nd fragment's bar that is 6 shapes, all in top-cell
        coordinates. The unlabelled bar at y=9000 is in no net."""
        polys = self.nets["A"]["polygons"]
        self.assertEqual(len(polys), 6)
        layers = sorted(self.ly.get_info(li).layer for li, _ in polys)
        self.assertEqual(layers, [68, 68, 68, 68, 68, 69])
        boxes = {p.bbox() for _li, p in polys}
        self.assertIn(db.Box(0, 0, 2000, 300), boxes)        # from the child cell
        self.assertIn(db.Box(10000, 0, 12000, 300), boxes)
        for net in self.nets.values():
            for _li, p in net["polygons"]:
                self.assertNotEqual(p.bbox(), db.Box(0, 9000, 2000, 9300))


class OverlapWithoutVia(unittest.TestCase):
    def test_same_net_metal_overlapping_a_label_without_a_via_is_its_own_fragment(self):
        """C's M1 bar and C's M2 strap cross with no V1 between them: two
        fragments. M1 labels are traced first, and the M2 label sits right
        over the already-traced M1 bar -- it must still start its own trace."""
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        ly, top, lj = build(tmp.name)
        m1, m2 = ly.layer(68, 20), ly.layer(69, 20)
        top.shapes(m1).insert(db.Box(19000, 100, 21000, 300))
        top.shapes(ly.layer(68, 5)).insert(db.Text("C", 19100, 200))
        top.shapes(m2).insert(db.Box(20000, 0, 20400, 3000))
        top.shapes(ly.layer(69, 5)).insert(db.Text("C", 20200, 200))   # over the M1 bar
        self.assertEqual(ka.trace_nets(ly, top, lj)["C"]["fragments"], 2)


class RipUpNet(unittest.TestCase):
    def test_removes_only_that_nets_router_shapes(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        ly, top, _lj = build(tmp.name)
        m1, m2 = ly.layer(68, 20), ly.layer(69, 20)
        top.shapes(m2).insert(db.Box(11000, 0, 11200, 6300)).set_property(ka.ROUTE_NET_PROP, "A")
        top.shapes(m1).insert(db.Box(3000, 6000, 4000, 6300)).set_property(ka.ROUTE_NET_PROP, "B")
        before_m1, before_m2 = top.shapes(m1).size(), top.shapes(m2).size()
        self.assertEqual(ka.rip_up_net(ly, top, "A"), 1)
        self.assertEqual(top.shapes(m2).size(), before_m2 - 1)
        self.assertEqual(top.shapes(m1).size(), before_m1)      # B's wire + all drawn shapes stay
        self.assertEqual(ka.rip_up_net(ly, top, "A"), 0)

    def test_tag_survives_a_gds_round_trip(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        ly, top, _lj = build(tmp.name)
        top.shapes(ly.layer(69, 20)).insert(db.Box(11000, 0, 11200, 6300)).set_property(
            ka.ROUTE_NET_PROP, "A")
        path = os.path.join(tmp.name, "t.gds")
        ly.write(path)
        ly2 = db.Layout()
        ly2.read(path)
        self.assertEqual(ka.rip_up_net(ly2, ly2.top_cell(), "A"), 1)


if __name__ == "__main__":
    unittest.main()


class NetDatatypeLabels(unittest.TestCase):
    """Internal nets are labelled on <metal>.net (sky130 x/23: Magic ignores
    it, so it never becomes an LVS port); every tool must still read it."""

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        ly, top, lj = build(self.tmp.name)
        with open(lj) as f:
            data = json.load(f)
        for e in data["Abstraction"]:
            if e["Layer"] in ("M1", "M2"):
                e["GdsDatatype"]["Net"] = 23
        with open(lj, "w") as f:
            json.dump(data, f)
        m1 = ly.layer(68, 20)
        top.shapes(m1).insert(db.Box(0, 12000, 2000, 12300))
        top.shapes(m1).insert(db.Box(5000, 12000, 7000, 12300))
        top.shapes(ly.layer(68, 23)).insert(db.Text("INT", 100, 12150))
        top.shapes(ly.layer(68, 23)).insert(db.Text("INT", 5100, 12150))
        self.ly, self.top, self.lj = ly, top, lj

    def tearDown(self):
        self.tmp.cleanup()

    def test_net_labels_name_nets_everywhere(self):
        metals, labels, vias, _d, _w = ka.load_layers(self.lj)
        self.assertIn("INT", ka.all_net_names(self.ly, self.top, labels))
        islands, _ = ka.net_islands(self.ly, self.top, metals, labels, vias, "INT")
        self.assertEqual(len(islands), 2)
        self.assertEqual(ka.net_name_for_point(self.ly, self.top, metals, labels, vias, 6000, 12150), "INT")
        self.assertEqual(ka.trace_nets(self.ly, self.top, self.lj)["INT"]["fragments"], 2)


class RoutedRectCleanup(unittest.TestCase):
    """Router rects painted into the layout must be on the 5 nm grid and at
    least the layer's min width (KLayout DRC caught x=-2587 and a 70 nm met1
    jog on routed nets; Magic missed both)."""

    def test_snaps_outward_to_grid(self):
        self.assertEqual(ka.legalize_rect(-2587, 1565, -2307, 1895, 140, 5), (-2590, 1565, -2305, 1895))

    def test_widens_a_narrow_piece_about_its_centre(self):
        self.assertEqual(ka.legalize_rect(20060, 10525, 20130, 10745, 140, 5), (20025, 10525, 20165, 10745))

    def test_leaves_a_legal_rect_alone(self):
        self.assertEqual(ka.legalize_rect(0, 0, 140, 500, 140, 5), (0, 0, 140, 500))


class NotchFill(unittest.TestCase):
    """A routed jog ending 25 nm short of the same net's pin pad leaves a
    notch inside one net's metal, which met1.2 still flags (KLayout + Magic
    both caught it on strong_arm_latch). fill_notches closes it."""

    def test_fills_a_same_net_notch_and_tags_it(self):
        ly = db.Layout(); ly.dbu = 0.001
        top = ly.create_cell("T"); m1 = ly.layer(68, 20)
        top.shapes(m1).insert(db.Box(5460, 2655, 5870, 2885))        # pin pad
        top.shapes(m1).insert(db.Box(5500, 2630, 5830, 2910))        # route, overlaps pad
        top.shapes(m1).insert(db.Box(5690, 2440, 5895, 2630))        # jog, 25 nm under the pad
        per_layer = {"M1": db.Region(top.begin_shapes_rec(m1)).merged()}
        n = ka.fill_notches(ly, top, per_layer, {"M1": (68, 20)}, {"M1": 140}, net_name="VSS")
        self.assertGreater(n, 0)
        after = db.Region(top.begin_shapes_rec(m1)).merged()
        self.assertTrue(after.notch_check(140).is_empty())
        tagged = [s for s in top.shapes(m1).each() if s.property(ka.ROUTE_NET_PROP) == "VSS"]
        self.assertEqual(len(tagged), n)

    def test_fills_the_notches_its_own_fill_leaves(self):
        """strong_arm_latch's OUTP M2 (exact CP-SAT placement, in the image):
        one pass's fill rects, each an edge pair's area, left three new notches
        against the stub beside them (m2.2 flagged 80 nm). Fill repeats until
        nothing is left."""
        ly = db.Layout(); ly.dbu = 0.001
        top = ly.create_cell("T"); m2 = ly.layer(69, 20)
        pts = [(-1715, 1820), (-1715, 2200), (-1685, 2200), (-1685, 2540), (-1715, 2540), (-1715, 2920),
               (-1375, 2920), (-1375, 2540), (-1405, 2540), (-1405, 2270), (-1120, 2270), (-1120, 2180),
               (-1000, 2180), (-1000, 3200), (-860, 3200), (-860, 2180), (-740, 2180), (-740, 1840),
               (-1375, 1840), (-1375, 1820)]
        top.shapes(m2).insert(db.Polygon([db.Point(x, y) for x, y in pts]))
        per_layer = {"M2": db.Region(top.begin_shapes_rec(m2)).merged()}
        n = ka.fill_notches(ly, top, per_layer, {"M2": (69, 20)}, {"M2": 320}, net_name="OUTP")
        self.assertGreater(n, 0)
        self.assertTrue(db.Region(top.begin_shapes_rec(m2)).merged().space_check(320).is_empty())


class SelfSymmetricNets(unittest.TestCase):
    """The xschem flow's self-symmetric nets ([net, axis, position nm] in its
    .sfp_pcells.json) reach the router as NDR self_symmetric_nets with the
    axis in microns."""

    def test_read_from_the_placement(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "x.sfp_pcells.json")
            with open(p, "w") as f:
                json.dump({"self_symmetric_nets": [["CLK", "V", 2520], ["TAIL", "V"]]}, f)
            self.assertEqual(ka.self_symmetric_nets_from_placement(p),
                             [("CLK", "V", 2.52), ("TAIL", "V", None)])
        self.assertEqual(ka.self_symmetric_nets_from_placement(None), [])

    def test_written_to_the_router_ndr(self):
        ly = db.Layout(); ly.dbu = 0.001
        top = ly.create_cell("T"); m1 = ly.layer(68, 20)
        top.shapes(m1).insert(db.Box(0, 0, 500, 300))
        top.shapes(m1).insert(db.Box(4540, 0, 5040, 300))
        islands = [{"M1": db.Region(db.Box(0, 0, 500, 300))}, {"M1": db.Region(db.Box(4540, 0, 5040, 300))}]
        with tempfile.TemporaryDirectory() as d:
            _p, ndr_path, _l = ka.build_router_inputs_multi(
                d, [("CLK", islands, None), ("TAIL", islands, None)], {}, 0.001, 1000, (0, 0, 6, 1),
                {"M1": 140}, self_symmetric_nets=[("CLK", "V", 2.52), ("TAIL", "V", None), ("GONE", "H", 1.0)])
            with open(ndr_path) as f:
                ndr = json.load(f)
        self.assertEqual(ndr[0]["self_symmetric_nets"], [["CLK", {"V": 2.52}], ["TAIL"]])


class NeckFill(unittest.TestCase):
    """A routed jog that meets a via pad over less than a wire width leaves a
    neck in one net's metal, which m2.1 flags (strong_arm-style LDO, TAIL
    beside an interleaved diff pair: 70 nm). fill_necks widens it."""

    def test_widens_a_neck_and_tags_it(self):
        ly = db.Layout(); ly.dbu = 0.001
        top = ly.create_cell("T"); m2 = ly.layer(69, 20)
        for b in [(19760, 11860, 19900, 15345), (19690, 15110, 19970, 15440),
                  (19970, 15370, 20220, 15640), (19925, 15440, 20265, 15570), (20220, 15570, 36190, 15850)]:
            top.shapes(m2).insert(db.Box(*b))
        per_layer = {"M2": db.Region(top.begin_shapes_rec(m2)).merged()}
        self.assertFalse(per_layer["M2"].width_check(140).is_empty())
        n = ka.fill_necks(ly, top, per_layer, {"M2": (69, 20)}, {"M2": 140}, net_name="TAIL")
        self.assertGreater(n, 0)
        self.assertTrue(db.Region(top.begin_shapes_rec(m2)).merged().width_check(140).is_empty())


class TouchingCuts(unittest.TestCase):
    """Two cuts of one net on one via layer that touch but differ merge into
    a non-rectangular cut (via.1a on strong_arm_latch's OUTP crossover: two
    via1 15 nm apart in y, abutting in x). The second is dropped -- both sit
    in the net's own overlapping metal, one carries the connection."""

    def test_a_touching_cut_is_dropped(self):
        rects = [("M1", -330, 9700, 70, 9970), ("V1", -130, 9755, 20, 9905), ("V1", -280, 9770, -130, 9920),
                 ("V1", 2000, 9755, 2150, 9905), ("V1", 2000, 9755, 2150, 9905)]
        kept = ka.drop_touching_cuts(rects, {"V1"})
        cuts = [r for r in kept if r[0] == "V1"]
        self.assertEqual(cuts, [("V1", -130, 9755, 20, 9905), ("V1", 2000, 9755, 2150, 9905),
                                ("V1", 2000, 9755, 2150, 9905)])            # identical repeats are harmless
        self.assertIn(("M1", -330, 9700, 70, 9970), kept)


class MinAreaFill(unittest.TestCase):
    """A via pad alone on a layer is often under that layer's min area
    (strong_arm_latch's CLK passing M2-M3-M4: met3 pads of 0.13 um2 against
    0.24 -- m3.6). fill_min_area grows it, away from other nets' metal."""

    def test_grows_a_small_pad_clear_of_a_neighbour(self):
        ly = db.Layout(); ly.dbu = 0.001
        top = ly.create_cell("T"); m3 = ly.layer(70, 20)
        pad = db.Box(5520, 6710, 5860, 7100)
        top.shapes(m3).insert(pad)
        foreign = db.Region(db.Box(6200, 6000, 7000, 7800))       # another net 340 nm to the right
        n = ka.fill_min_area(ly, top, {"M3": db.Region(pad)}, {"M3": (70, 20)}, {"M3": 240000},
                             {"M3": foreign}, {"M3": 300}, net_name="CLK")
        self.assertEqual(n, 1)
        own = db.Region(top.begin_shapes_rec(m3)).merged()
        self.assertGreaterEqual(own.area(), 240000)
        self.assertTrue((own.sized(299) & foreign).is_empty())    # still 300 nm from the neighbour
        tagged = [s for s in top.shapes(m3).each() if s.property(ka.ROUTE_NET_PROP) == "CLK"]
        self.assertEqual(len(tagged), 1)

    def test_min_areas_come_from_layers_json(self):
        areas = ka.load_min_areas("/data1/scratch/signal_flow_placer/bench/primitives/lib/sky130.layers.json")
        self.assertEqual(areas["M3"], 240000)
        self.assertEqual(areas["M1"], 83000)


class PlacementLvsNetlist(unittest.TestCase):
    """The netlist a placement must match is its own LVS netlist (the
    schematic plus the dummies the arrays carry), not xschem's netlist: the
    user's LDO failed LVS on one floating dummy PMOS when given ldo.spice."""

    def test_from_the_placement_json_else_beside_it(self):
        with tempfile.TemporaryDirectory() as d:
            pj = os.path.join(d, "ldo_placed.sfp_pcells.json")
            lvs = os.path.join(d, "ldo.lvs.sp")
            open(lvs, "w").write(".subckt ldo\n.ends\n")
            with open(pj, "w") as f:
                json.dump({"top": "ldo", "lvs_netlist": lvs}, f)
            self.assertEqual(ka.placement_lvs_netlist(pj), lvs)
            with open(pj, "w") as f:                       # an older placement: no key
                json.dump({"top": "ldo"}, f)
            self.assertEqual(ka.placement_lvs_netlist(pj), lvs)
            self.assertEqual(ka.placement_lvs_netlist(pj, top="ldo"), lvs)
            self.assertIsNone(ka.placement_lvs_netlist(pj, top="comparator"))  # another layout open
            os.remove(lvs)
            self.assertIsNone(ka.placement_lvs_netlist(pj))
        self.assertIsNone(ka.placement_lvs_netlist(None))

    def test_why_lvs_failed(self):
        text = ("Netlists match uniquely with property errors.\n"
                "sky130_fd_pr__nfet_01v8:MTAIL1 vs. sky130_fd_pr__nfet_01v8:3:\n"
                " W circuit1: 2   circuit2: 160   (delta=195%, cutoff=1%)\n"
                "Final result: Circuits match uniquely.\nProperty errors were found.\n")
        why = ka.lvs_failure_lines(text)
        self.assertIn("Netlists match uniquely with property errors.", why)
        self.assertIn(" W circuit1: 2   circuit2: 160   (delta=195%, cutoff=1%)", why)
        self.assertEqual(ka.lvs_failure_lines("Final result: Circuits match uniquely.\n"), [])

    def test_the_magic_lvs_verdict(self):
        self.assertTrue(ka.lvs_matched("...\nFinal result: Circuits match uniquely.\n"))
        self.assertFalse(ka.lvs_matched("Netlists do not match.\nFinal result: Top level cell failed pin matching.\n"))
        # the user's strong_arm_latch against a stale netlist (old sizes):
        # netgen says "match uniquely" -- then lists W property errors
        self.assertFalse(ka.lvs_matched(
            "Netlists match uniquely with property errors.\n"
            " W circuit1: 1   circuit2: 10   (delta=164%, cutoff=1%)\n"
            "Final result: Circuits match uniquely.\nProperty errors were found.\n"))


class MinSpacingFromLayers(unittest.TestCase):
    """layers.json's MinSpacing is the spacing rule; pitch - width only
    stands in without one. The router packs to MinSpacing, so the notch fill
    must not 'close' gaps the router left legally (a 185 nm met1 gap filled
    as a notch reached 110 nm from another net, m1.2 on strong_arm_latch)."""

    def test_min_spaces_prefer_min_spacing(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "l.json")
            with open(p, "w") as f:
                json.dump({"Abstraction": [
                    {"Layer": "M1", "GdsLayerNo": 68, "GdsDatatype": {"Draw": 20}, "Direction": "H",
                     "Pitch": 340, "Width": 140, "MinSpacing": 150},
                    {"Layer": "M2", "GdsLayerNo": 69, "GdsDatatype": {"Draw": 20}, "Direction": "V",
                     "Pitch": 460, "Width": 140}]}, f)
            ka.load_layers(p)
            self.assertEqual(ka.min_spaces({"M1": 140, "M2": 140}), {"M1": 150, "M2": 320})


class RegularizeCuts(unittest.TestCase):
    """The router's crossover mirror can merge two same-net vias 30 nm apart
    into one 0.15 x 0.18 cut (strong_arm_latch OUTP, via.1a_b). A cut bigger
    than its layer's cut size becomes one cut of that size, centred on the
    grid: both pads were sized around the two, so it stays enclosed."""

    def test_oversized_cut_becomes_one_centred_cut(self):
        rects = [("M1", 2080, 8580, 2340, 8930), ("V1", 2135, 8665, 2285, 8845), ("V1", 100, 100, 250, 250)]
        out = ka.regularize_cuts(rects, {"V1": (150, 150)}, grid=5)
        self.assertEqual(out, [("M1", 2080, 8580, 2340, 8930), ("V1", 2135, 8680, 2285, 8830), ("V1", 100, 100, 250, 250)])

    def test_cut_sizes_come_from_layers_json(self):
        ka.load_layers("/data1/scratch/signal_flow_placer/bench/primitives/lib/sky130.layers.json")
        self.assertEqual(ka.cut_sizes()["V1"], (150, 150))
        self.assertEqual(ka.cut_sizes()["V2"], (200, 200))
