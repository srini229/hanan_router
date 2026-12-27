#!/usr/bin/env python3
"""-toplayer / $HANAN_TOP_LAYER and the NDR "lengths" targets, on small layouts whose lengths are known by hand.

The layer table has six metals, M1..M6, and stops signals at M4, as a table of a kit with thick top metals does. Every
pin is a 4 x 4 um square given by its centre, so the length of a route without a detour is the Manhattan distance
between the centres."""
import json
import os
import re
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROUTER = os.path.abspath(os.environ.get("HANAN_ROUTER", os.path.join(HERE, "..", "hanan_router")))
PIN = 4000
LINE = re.compile(r"^LENGTH NET TOP_0 (\S+) (.*)$", re.M)


def layer_table():
    metals = [{"Layer": f"M{i}", "GdsLayerNo": 10 * i, "GdsDatatype": {"Draw": 0}, "Direction": "VH"[i % 2],
               "Pitch": 4000, "Width": 2000, "MinSpacing": 2000, "MinArea": 4000000, "Offset": 0,
               "UnitR": {"Mean": 10}} for i in range(1, 7)]
    vias = [{"Layer": f"V{i}", "GdsLayerNo": 10 * i + 5, "GdsDatatype": {"Draw": 0}, "Stack": [f"M{i}", f"M{i + 1}"],
             "WidthX": 1000, "WidthY": 1000, "SpaceX": 1000, "SpaceY": 1000, "VencA_L": 500, "VencA_H": 500,
             "VencP_L": 500, "VencP_H": 500, "R": {"Mean": 5}} for i in range(1, 6)]
    return {"ScaleFactor": 1, "ManufacturingGrid": 5, "Abstraction": metals + vias,
            "design_info": {"top_signal_routing_layer": "M4", "bottom_signal_routing_layer": "M2"}}


def macro(layer):
    return (f"MACRO P{layer}\n  UNITS\n    DATABASE MICRONS UNITS 1;\n  END UNITS\n  ORIGIN 0 0 ;\n  FOREIGN P{layer} 0 0 ;\n"
            f"  SIZE {PIN} BY {PIN} ;\n  PIN P\n    DIRECTION INOUT ;\n    USE SIGNAL ;\n    PORT\n      LAYER {layer} ;\n"
            f"        RECT 0 0 {PIN} {PIN} ;\n    END\n  END P\nEND P{layer}\n")


class Routed(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.d, True)

    def route(self, nets, args=("-toplayer", "M6"), env=None, obstacles=None):
        """nets: {name: (pins, extra NDR keys)}, pins {instance: (layer, x, y)}. Returns (exit code, route.log, err.log, DEF)."""
        insts, ndr = [], []
        for name, (pins, keys) in nets.items():
            for inst, (layer, x, y) in pins.items():
                insts.append({"instance_name": inst, "abstract_template_name": "P" + layer,
                              "concrete_template_name": "P" + layer, "fa_map": [{"formal": "P", "actual": name}],
                              "transformation": {"oX": x - PIN // 2, "oY": y - PIN // 2, "sX": 1, "sY": 1}})
            ndr.append(dict(name=name, **keys))
        module = {"module": "TOP_0", "directions": {"M5": "O", "M6": "O"}, "nets": ndr}
        if obstacles:
            module["obstacles"] = [{"shapes": obstacles}]
        box = [0, 0, PIN, PIN]
        placement = {"global_signals": [],
                     "leaves": [{"abstract_name": f"PM{i}", "concrete_name": f"PM{i}", "bbox": box,
                                 "terminals": [{"name": "P", "rect": box}]} for i in range(1, 7)],
                     "modules": [{"abstract_name": "TOP", "concrete_name": "TOP_0", "bbox": [0, 0, 200000, 200000],
                                  "instances": insts, "parameters": []}]}
        for f, data in (("layers.json", layer_table()), ("netlist.json", placement), ("ndr.json", [module])):
            with open(os.path.join(self.d, f), "w") as out:
                json.dump(data, out)
        with open(os.path.join(self.d, "cells.lef"), "w") as out:
            out.write("".join(macro(f"M{i}") for i in range(1, 7)))
        e = {k: v for k, v in os.environ.items() if not k.startswith("HANAN_")}
        e.update(env or {})
        p = subprocess.run([ROUTER, "-d", "layers.json", "-p", "netlist.json", "-l", "cells.lef", "-ndr", "ndr.json",
                            "-o", "./", *args], cwd=self.d, env=e, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                           timeout=60)

        def read(f):
            f = os.path.join(self.d, f)
            if not os.path.exists(f):
                return ""
            with open(f) as inp:
                return inp.read()
        return p.returncode, read("route.log"), read("err.log"), read("TOP_0.def")

    def lengths(self, log):
        return LINE.findall(log)


def straight(layer="M6", **keys):
    return {"A": ({"I0": (layer, 20000, 20000), "I1": (layer, 120000, 20000)}, keys)}


class TopLayer(Routed):
    def unrouted(self, log):
        return int(re.search(r"ROUTE_SUMMARY module=TOP_0 nets=1 unrouted=(\d+)", log)[1])

    def test_the_table_decides_by_default(self):
        _, log, _, _ = self.route(straight(), args=())
        self.assertEqual(self.unrouted(log), 1)              # M6 pins, signals stop at M4

    def test_the_option_opens_the_higher_metals(self):
        rc, log, _, deff = self.route(straight())
        self.assertEqual((rc, self.unrouted(log)), (0, 0))
        self.assertIn("+ RECT M6", deff)

    def test_the_environment_does_the_same(self):
        _, log, _, _ = self.route(straight(), args=(), env={"HANAN_TOP_LAYER": "M6"})
        self.assertEqual(self.unrouted(log), 0)

    def test_the_option_wins_over_the_environment(self):
        _, log, _, _ = self.route(straight(), args=("-toplayer", "M4"), env={"HANAN_TOP_LAYER": "M6"})
        self.assertEqual(self.unrouted(log), 1)

    def test_vias_reach_the_higher_metal(self):
        nets = {"A": ({"I0": ("M4", 20000, 20000), "I1": ("M6", 120000, 20000)}, {})}
        _, log, _, deff = self.route(nets)
        self.assertEqual(self.unrouted(log), 0)
        self.assertIn("+ RECT V4", deff)
        self.assertIn("+ RECT V5", deff)

    def test_a_name_that_is_no_routing_metal_is_an_error(self):
        for name in ("M9", "V5", "M1"):                      # unknown, a via, below the bottom signal layer (M2)
            with self.subTest(name):
                rc, _, err, deff = self.route(straight(), args=("-toplayer", name))
                self.assertEqual(rc, 1)
                self.assertIn(f"-toplayer '{name}' is not a routing metal", err)
                self.assertEqual(deff, "")

    def test_a_wrong_name_in_the_environment_is_an_error(self):
        rc, _, err, _ = self.route(straight(), args=(), env={"HANAN_TOP_LAYER": "M9"})
        self.assertEqual(rc, 1)
        self.assertIn("'M9' is not a routing metal", err)


class Lengths(Routed):
    def test_two_pins_need_no_names(self):
        _, log, _, _ = self.route(straight(lengths=[{"target": 100000}]))
        (net, text), = self.lengths(log)
        self.assertEqual(net, "A")
        self.assertIn(" : 100000 target=100000 tolerance=0 diff=0 OK", text)
        self.assertIn("LENGTH_SUMMARY checked=1 off_target=0", log)

    def test_a_bend_counts_both_legs(self):
        nets = {"A": ({"I0": ("M6", 20000, 20000), "I1": ("M6", 120000, 80000)}, {"lengths": [{"target": 160000}]})}
        _, log, _, _ = self.route(nets)
        self.assertIn(": 160000 target=160000", self.lengths(log)[0][1])

    def test_vias_add_nothing(self):
        nets = {"A": ({"I0": ("M4", 20000, 20000), "I1": ("M6", 120000, 20000)}, {"lengths": [{"target": 100000}]})}
        _, log, _, _ = self.route(nets)
        self.assertIn(": 100000 target=100000", self.lengths(log)[0][1])

    def test_each_arm_of_a_tee(self):
        pins = {"I0": ("M6", 20000, 20000), "I1": ("M6", 120000, 20000), "I2": ("M6", 60000, 90000)}
        want = {("I0/P", "I1/P"): 100000, ("I0/P", "I2/P"): 110000, ("I1/P", "I2/P"): 130000}
        rules = [{"from": a, "to": b, "target": t} for (a, b), t in want.items()]
        _, log, _, _ = self.route({"A": (pins, {"lengths": rules})})
        self.assertEqual([t.split(" target")[0] for _, t in self.lengths(log)],
                         [f"{a} -> {b} : {t}" for (a, b), t in want.items()])
        self.assertIn("LENGTH_SUMMARY checked=3 off_target=0", log)

    def test_tolerance_is_inclusive_and_works_both_ways(self):
        rules = [{"target": t, "tolerance": 1000} for t in (99000, 101000, 98999, 101001)]
        rc, log, _, _ = self.route(straight(lengths=rules))
        self.assertEqual([t.endswith("OFF TARGET") for _, t in self.lengths(log)], [False, False, True, True])
        self.assertIn("diff=-1001 OFF TARGET", self.lengths(log)[3][1])
        self.assertIn("LENGTH_SUMMARY checked=4 off_target=2", log)
        self.assertEqual(rc, 0)                              # a report, not a failure

    def test_a_detour_is_reported(self):
        wall = {f"M{i}": [[60000, 0, 70000, 60000]] for i in range(1, 7)}
        _, log, _, _ = self.route(straight(lengths=[{"target": 100000, "tolerance": 1000}]), obstacles=wall)
        text = self.lengths(log)[0][1]
        self.assertTrue(text.endswith("OFF TARGET"), text)
        self.assertGreaterEqual(int(re.search(r" : (\d+) ", text)[1]), 100000 + 2 * (60000 - 20000))

    def test_an_open_net_has_no_length(self):
        _, log, _, _ = self.route(straight(lengths=[{"target": 100000}]), args=())
        self.assertIn(": OPEN target=100000", self.lengths(log)[0][1])
        self.assertIn("LENGTH_SUMMARY checked=1 off_target=1", log)

    def test_pins_that_cannot_be_told_are_not_checked(self):
        nets = straight(lengths=[{"from": "I0/P", "to": "I7/P", "target": 1}])
        nets["B"] = ({"I2": ("M6", 20000, 60000), "I3": ("M6", 60000, 60000), "I4": ("M6", 120000, 60000)},
                     {"lengths": [{"target": 1}]})
        _, log, _, _ = self.route(nets)
        got = dict(self.lengths(log))
        self.assertEqual(got["A"], ": NOT CHECKED, no pin I7/P on this net")
        self.assertEqual(got["B"], ': NOT CHECKED, the net has 3 pins: name "from" and "to"')
        self.assertIn("LENGTH_SUMMARY checked=2 off_target=2", log)

    def test_a_malformed_entry_is_skipped_with_a_message(self):
        bad = [{"from": "I0/P", "to": "I1/P"}, {"target": "100"}, {"target": 1, "tolerance": "x"},
               {"from": "I0/P", "target": 1}, 5]
        _, log, err, _ = self.route(straight(lengths=bad + [{"target": 100000}]))
        self.assertEqual(err.count("lengths : net A"), len(bad))
        self.assertIn("LENGTH_SUMMARY checked=1 off_target=0", log)

    def test_targets_change_no_route_and_print_nothing_when_absent(self):
        _, log, _, plain = self.route(straight())
        self.assertNotIn("LENGTH", log.replace("WIRELENGTH", ""))
        _, _, _, checked = self.route(straight(lengths=[{"target": 1}]))
        self.assertTrue(plain)
        self.assertEqual(plain, checked)

    def test_targets_are_in_the_placement_units(self):
        nets = straight(lengths=[{"target": 100000, "tolerance": 3}])
        _, log, _, _ = self.route(nets, args=("-toplayer", "M6", "-uu", "2", "-s"))
        self.assertIn("target=200000 tolerance=6", self.lengths(log)[0][1])


if __name__ == "__main__":
    unittest.main()
