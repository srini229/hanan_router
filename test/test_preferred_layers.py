#!/usr/bin/env python3
"""preferred_layers and the layer table's costs: listed layers keep them, the others are a dear last resort.

One net joins two M1 pins 100 um apart; M1 and M2 are both open in both directions, so which of them carries the wire
is a matter of cost alone. An obstacle over the whole height closes a layer between the pins."""
import json
import os
import re
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROUTER = os.path.abspath(os.environ.get("HANAN_ROUTER", os.path.join(HERE, "..", "hanan_router")))
PIN = 2000
WALL = [60000, 0, 64000, 60000]


def table(m1, m2):
    metal = [{"Layer": n, "GdsLayerNo": g, "GdsDatatype": {"Draw": 0}, "Direction": "O", "Pitch": 2000, "Width": 1000,
              "MinSpacing": 1000, "Offset": 0, "UnitR": {"Mean": r}} for n, g, r in (("M1", 10, m1), ("M2", 20, m2))]
    via = {"Layer": "V1", "GdsLayerNo": 15, "GdsDatatype": {"Draw": 0}, "Stack": ["M1", "M2"], "WidthX": 500,
           "WidthY": 500, "SpaceX": 500, "SpaceY": 500, "VencA_L": 250, "VencA_H": 250, "VencP_L": 250,
           "VencP_H": 250, "R": {"Mean": 5}}
    return {"ScaleFactor": 1, "ManufacturingGrid": 5, "Abstraction": metal + [via],
            "design_info": {"top_signal_routing_layer": "M2", "bottom_signal_routing_layer": "M1"}}


LEF = (f"MACRO PAD\n  UNITS\n    DATABASE MICRONS UNITS 1;\n  END UNITS\n  ORIGIN 0 0 ;\n  FOREIGN PAD 0 0 ;\n"
       f"  SIZE {PIN} BY {PIN} ;\n  PIN P\n    DIRECTION INOUT ;\n    USE SIGNAL ;\n    PORT\n      LAYER M1 ;\n"
       f"        RECT 0 0 {PIN} {PIN} ;\n    END\n  END P\nEND PAD\n")


class PreferredLayers(unittest.TestCase):
    dy = 0                                                   # the pins are in line

    def wires(self, m1, m2, preferred=None, obstacles=None):
        """Routes the net; returns the length on each metal of its wires (pads and pins are left out)."""
        d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, d, True)
        inst = [{"instance_name": n, "abstract_template_name": "PAD", "concrete_template_name": "PAD",
                 "fa_map": [{"formal": "P", "actual": "A"}],
                 "transformation": {"oX": x, "oY": y, "sX": 1, "sY": 1}}
                for n, x, y in (("I0", 10000, 29000), ("I1", 110000, 29000 + self.dy))]
        placement = {"global_signals": [],
                     "leaves": [{"abstract_name": "PAD", "concrete_name": "PAD", "bbox": [0, 0, PIN, PIN],
                                 "terminals": [{"name": "P"}]}],
                     "modules": [{"abstract_name": "TOP", "concrete_name": "TOP_0", "bbox": [0, 0, 122000, 60000],
                                  "parameters": [], "instances": inst}]}
        net = {"name": "A"}
        if preferred:
            net["preferred_layers"] = preferred
        ndr = {"module": "TOP_0", "nets": [net]}
        if obstacles:
            ndr["obstacles"] = [{"shapes": obstacles}]
        for f, data in (("layers.json", table(m1, m2)), ("netlist.json", placement), ("ndr.json", [ndr])):
            with open(os.path.join(d, f), "w") as out:
                json.dump(data, out)
        with open(os.path.join(d, "cells.lef"), "w") as out:
            out.write(LEF)
        env = {k: v for k, v in os.environ.items() if not k.startswith("HANAN_")}
        subprocess.run([ROUTER, "-d", "layers.json", "-p", "netlist.json", "-l", "cells.lef", "-ndr", "ndr.json",
                        "-o", "./"], cwd=d, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=60)
        with open(os.path.join(d, "route.log")) as inp:
            log = inp.read()
        self.assertIn("unrouted=0", log)
        self.assertNotIn("SHORT", log)
        self.assertIn("router-caused spacing violations = 0", log)
        length = {"M1": 0, "M2": 0}
        with open(os.path.join(d, "TOP_0.def")) as inp:
            for layer, *r in re.findall(r"RECT (M\d) \( (\S+) (\S+) \) \( (\S+) (\S+) \)", inp.read()):
                x1, y1, x2, y2 = map(int, r)
                if max(x2 - x1, y2 - y1) > 2 * PIN:
                    length[layer] += max(x2 - x1, y2 - y1)
        return length

    def test_listed_layers_keep_their_costs(self):
        for m1, m2, used in ((9000, 10, "M2"), (10, 9000, "M1")):
            with self.subTest(m1=m1, m2=m2):
                w = self.wires(m1, m2, ["M1", "M2"])
                self.assertGreater(w[used], 80000)
                self.assertLess(sum(w.values()) - w[used], 20000)

    def test_a_cost_above_ten_thousand_is_dear_not_closed(self):
        w = self.wires(5000000, 10, ["M1", "M2"])
        self.assertGreater(w["M2"], 80000)
        self.assertLess(w["M1"], 20000)

    def test_an_unlisted_layer_is_left_alone_even_if_cheaper(self):
        w = self.wires(9000, 1, ["M1"])
        self.assertEqual(w["M2"], 0)

    def test_an_unlisted_layer_is_the_last_resort(self):
        w = self.wires(10, 10, ["M1"], {"M1": [WALL]})
        self.assertGreater(w["M2"], 0)
        self.assertLess(w["M2"], 20000)                      # over the wall and back down

    def test_obstacles_on_an_unlisted_layer_are_seen(self):
        # M2 is closed over the wall but for a gap near the top: the wire must go through the gap
        w = self.wires(10, 10, ["M1"], {"M1": [WALL], "M2": [[60000, 0, 64000, 50000]]})
        self.assertGreater(w["M1"] + w["M2"], 130000)     # 100 um without the obstacles


class PinsApart(PreferredLayers):
    dy = 10000


if __name__ == "__main__":
    unittest.main()
