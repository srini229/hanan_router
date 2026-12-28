#!/usr/bin/env python3
"""A net named in routing_order that the first attempt leaves open gets the later attempts' modes like any other.

Two cells, each with a pin P that has a tab of its own metal drawn as OBS next to it, inside a U of other metal. Until
an attempt traces same-net metal (the third does) the tab is an obstacle and P has no way out, whatever the order. A
second net, F, joins two free pads."""
import json
import os
import re
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROUTER = os.path.abspath(os.environ.get("HANAN_ROUTER", os.path.join(HERE, "..", "hanan_router")))
METAL = {"GdsDatatype": {"Draw": 0}, "Direction": "O", "Pitch": 460, "Width": 230, "MinSpacing": 230, "Offset": 0}
LAYERS = {"ScaleFactor": 1, "ManufacturingGrid": 5,
          "Abstraction": [dict(METAL, Layer="M1", GdsLayerNo=10, UnitR={"Mean": 100}),
                          dict(METAL, Layer="M2", GdsLayerNo=20, UnitR={"Mean": 50}),
                          {"Layer": "V1", "GdsLayerNo": 15, "GdsDatatype": {"Draw": 0}, "Stack": ["M1", "M2"],
                           "WidthX": 260, "WidthY": 260, "SpaceX": 260, "SpaceY": 260, "VencA_L": 60, "VencA_H": 60,
                           "VencP_L": 60, "VencP_H": 60, "R": {"Mean": 5}}],
          "design_info": {"top_signal_routing_layer": "M2", "bottom_signal_routing_layer": "M1"}}
PIN = (1550, 1445, 1830, 2385)
TAB = (1435, 1715, 1550, 2055)
U = [(975, 1105, 1205, 2690), (975, 2690, 2130, 2930), (2130, 1715, 2390, 2930)]


def macro(name, w, h, pin, obs=()):
    def rect(r):
        return "        RECT %d %d %d %d ;\n" % tuple(r)
    s = (f"MACRO {name}\n  UNITS\n    DATABASE MICRONS UNITS 1;\n  END UNITS\n  ORIGIN 0 0 ;\n  FOREIGN {name} 0 0 ;\n"
         f"  SIZE {w} BY {h} ;\n  PIN P\n    DIRECTION INOUT ;\n    USE SIGNAL ;\n    PORT\n      LAYER M1 ;\n{rect(pin)}"
         f"    END\n  END P\n")
    if obs:
        s += "  OBS\n" + "".join("    LAYER M1 ;\n" + rect(r) for r in obs) + "  END\n"
    return s + f"END {name}\n"


class RoutingOrder(unittest.TestCase):
    def route(self, order, args=()):
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, True)

        def inst(name, cell, net, x, y):
            return {"instance_name": name, "abstract_template_name": cell, "concrete_template_name": cell,
                    "fa_map": [{"formal": "P", "actual": net}], "transformation": {"oX": x, "oY": y, "sX": 1, "sY": 1}}

        def leaf(name, w, h):
            return {"abstract_name": name, "concrete_name": name, "bbox": [0, 0, w, h], "terminals": [{"name": "P"}]}
        placement = {"global_signals": [], "leaves": [leaf("CELL", 3380, 4445), leaf("PAD", 400, 400)],
                     "modules": [{"abstract_name": "TOP", "concrete_name": "TOP_0", "bbox": [0, 0, 20000, 12000],
                                  "parameters": [],
                                  "instances": [inst("I0", "CELL", "A", 1000, 1000), inst("I1", "CELL", "A", 12000, 1000),
                                                inst("F0", "PAD", "F", 1000, 9000), inst("F1", "PAD", "F", 15000, 9000)]}]}
        ndr = {"module": "TOP_0"}
        if order:
            ndr["routing_order"] = order
        for f, data in (("layers.json", LAYERS), ("netlist.json", placement), ("ndr.json", [ndr])):
            with open(os.path.join(d, f), "w") as out:
                json.dump(data, out)
        with open(os.path.join(d, "cells.lef"), "w") as out:
            out.write(macro("CELL", 3380, 4445, PIN, [TAB] + U) + macro("PAD", 400, 400, (0, 0, 400, 400)))
        env = {k: v for k, v in os.environ.items() if not k.startswith("HANAN_")}
        subprocess.run([ROUTER, "-d", "layers.json", "-p", "netlist.json", "-l", "cells.lef", "-ndr", "ndr.json",
                        "-o", "./", "-v", "1", *args], cwd=d, env=env, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, timeout=60)
        with open(os.path.join(d, "route.log")) as inp:
            log = inp.read()
        orders = re.findall(r"ROUTING_ORDER attempt=(\d+) .* : (.*)", log)
        return int(re.search(r"ROUTE_SUMMARY module=TOP_0 nets=2 unrouted=(\d+)", log)[1]), orders, log

    def test_the_first_attempt_leaves_the_net_open(self):
        self.assertEqual(self.route(None, ("-reorder", "0"))[0], 1)       # or the tests below show nothing

    def test_without_an_order_the_net_is_routed(self):
        self.assertEqual(self.route(None)[0], 0)

    def test_a_listed_net_is_routed(self):
        for order in (["A"], ["F", "A"], ["A", "F"]):                     # one net left to permute, then none
            with self.subTest(order=order):
                unrouted, orders, log = self.route(order)
                self.assertEqual(unrouted, 0)
                self.assertFalse(re.search("SHORT.*between", log))
                self.assertTrue(re.search("router-caused spacing violations = 0", log))
                for _, o in orders:                                       # and the order is kept in every attempt
                    self.assertEqual(o.split(", ")[:len(order)], order)


if __name__ == "__main__":
    unittest.main()
