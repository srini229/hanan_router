#!/usr/bin/env python3
"""What the router reports about its input and its result: wires on obstacles (SHORT), and NDR keys it does not know.

One cell of 20 x 20 um has pins A, B (left, right) and OBS metal given per test; two more pins, one per net, lie outside
it to the left and right. All metal is on M2, the only routing layer, so a wire's way is known."""
import json
import os
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROUTER = os.path.abspath(os.environ.get("HANAN_ROUTER", os.path.join(HERE, "..", "hanan_router")))
LAYERS = {"ScaleFactor": 1, "ManufacturingGrid": 5,
          "Abstraction": [{"Layer": f"M{i}", "GdsLayerNo": 10 * i, "GdsDatatype": {"Draw": 0}, "Direction": "O",
                           "Pitch": 2000, "Width": 1000, "MinSpacing": 1000, "Offset": 0, "UnitR": {"Mean": 10}}
                          for i in (1, 2)] +
                         [{"Layer": "V1", "GdsLayerNo": 15, "GdsDatatype": {"Draw": 0}, "Stack": ["M1", "M2"],
                           "WidthX": 500, "WidthY": 500, "SpaceX": 500, "SpaceY": 500, "VencA_L": 250, "VencA_H": 250,
                           "VencP_L": 250, "VencP_H": 250, "R": {"Mean": 5}}],
          "design_info": {"top_signal_routing_layer": "M2", "bottom_signal_routing_layer": "M2"}}
A, B = (4000, 8000, 6000, 12000), (14000, 8000, 16000, 12000)


def macro(name, size, pins, obs=()):
    def rect(r):
        return "        RECT %d %d %d %d ;\n" % tuple(r)
    s = (f"MACRO {name}\n  UNITS\n    DATABASE MICRONS UNITS 1;\n  END UNITS\n  ORIGIN 0 0 ;\n  FOREIGN {name} 0 0 ;\n"
         f"  SIZE {size} BY {size} ;\n")
    for p, r in pins.items():
        s += f"  PIN {p}\n    DIRECTION INOUT ;\n    USE SIGNAL ;\n    PORT\n      LAYER M2 ;\n{rect(r)}    END\n  END {p}\n"
    if obs:
        s += "  OBS\n" + "".join("    LAYER M2 ;\n" + rect(r) for r in obs) + "  END\n"
    return s + f"END {name}\n"


class Reports(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.d, True)

    def route(self, obs=(), module=None, nets=None):
        """Returns (exit code, route.log, err.log)."""
        def inst(name, cell, x, y, pins):
            return {"instance_name": name, "abstract_template_name": cell, "concrete_template_name": cell,
                    "fa_map": [{"formal": f, "actual": a} for f, a in pins.items()],
                    "transformation": {"oX": x, "oY": y, "sX": 1, "sY": 1}}

        def leaf(name, size, pins):
            return {"abstract_name": name, "concrete_name": name, "bbox": [0, 0, size, size],
                    "terminals": [{"name": p} for p in pins]}
        placement = {"global_signals": [], "leaves": [leaf("CELL", 20000, "AB"), leaf("PAD", 2000, "P")],
                     "modules": [{"abstract_name": "TOP", "concrete_name": "TOP_0", "bbox": [0, 0, 60000, 60000],
                                  "parameters": [],
                                  "instances": [inst("I0", "CELL", 20000, 20000, {"A": "A", "B": "B"}),
                                                inst("PA", "PAD", 4000, 29000, {"P": "A"}),
                                                inst("PB", "PAD", 54000, 29000, {"P": "B"})]}]}
        ndr = [dict({"module": "TOP_0", "nets": nets or []}, **(module or {}))]
        for f, data in (("layers.json", LAYERS), ("netlist.json", placement), ("ndr.json", ndr)):
            with open(os.path.join(self.d, f), "w") as out:
                json.dump(data, out)
        with open(os.path.join(self.d, "cells.lef"), "w") as out:
            out.write(macro("CELL", 20000, {"A": A, "B": B}, obs) + macro("PAD", 2000, {"P": (0, 0, 2000, 2000)}))
        env = {k: v for k, v in os.environ.items() if not k.startswith("HANAN_")}
        p = subprocess.run([ROUTER, "-d", "layers.json", "-p", "netlist.json", "-l", "cells.lef", "-ndr", "ndr.json",
                            "-o", "./"], cwd=self.d, env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                           timeout=60)
        out = []
        for f in ("route.log", "err.log"):
            with open(os.path.join(self.d, f)) as inp:
                out.append(inp.read())
        self.assertIn("unrouted=0", out[0])
        return (p.returncode, *out)


class Shorts(Reports):
    def test_no_obstacle_no_short(self):
        self.assertNotIn("SHORT", self.route()[1])

    def test_metal_continuous_with_the_pin_is_the_nets_own(self):
        # a bar from A's pin towards the pad, drawn as OBS: the wire runs over it
        self.assertNotIn("SHORT", self.route([(1000, 9000, 6000, 11000)])[1])

    def test_an_obstacle_over_both_pins_is_reported(self):
        # the bounding box of an L- or U-shaped polygon that itself touches neither pin
        _, log, _ = self.route([(2000, 6000, 18000, 14000)])
        for net in "AB":
            self.assertIn(f"SHORT between {net} & obstacle @ layer : 1 (the obstacle covers pins of A B", log)
        self.assertEqual(log.count("SHORT between"), 2)      # each once, not once per routing pass
        self.assertIn("SHORT_SUMMARY module TOP_0 : 2 short(s)", log)


class NDRKeys(Reports):
    def warnings(self, **kw):
        rc, log, err = self.route(**kw)
        self.assertEqual(rc, 0)
        w = [l for l in log.splitlines() if l.startswith("NDR WARNING")]
        self.assertEqual(w, [l for l in err.splitlines() if l.startswith("NDR WARNING")])
        return w

    def test_known_keys_and_comments_are_silent(self):
        net = {"name": "A", "widths": {"M2": 1000}, "spaces": {"M2": 1000}, "preferred_layers": ["M2"],
               "large_detour": "allowed", "cap_critical": True, "cap_weight": 1, "_note": "x"}
        self.assertEqual(self.warnings(nets=[net], module={"routing_order": ["A"], "use_pin_width": 0, "_why": 1}), [])

    def test_an_unknown_module_key(self):
        self.assertEqual(self.warnings(module={"route_search_area": "adaptive"}),
                         ['NDR WARNING TOP_0 : unknown key "route_search_area" ignored'])

    def test_a_singular_is_corrected(self):
        self.assertEqual(self.warnings(nets=[{"name": "A", "width": {"M2": 1000}}]),
                         ['NDR WARNING TOP_0 net A : unknown key "width" ignored ; did you mean "widths"?'])

    def test_do_not_route_on_a_net_points_to_the_module_list(self):
        self.assertEqual(self.warnings(nets=[{"name": "A", "do_not_route": 1}]),
                         ['NDR WARNING TOP_0 net A : unknown key "do_not_route" ignored ; '
                          'list the net in the module\'s "do_not_route"'])


if __name__ == "__main__":
    unittest.main()
