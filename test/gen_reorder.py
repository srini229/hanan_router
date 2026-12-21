#!/usr/bin/env python3
"""The net-ordering smoke fixtures: N two-pin nets that all cross one another through one gap in a wall.

The left pins run up the block and the right pins run down it, so every pair of nets crosses, and a wall on M1 to M4
down the middle leaves them one gap to do it in. How many get through depends on the order they are routed in,
which is what the -reorder search works on. A wide gap lets a good order route them all; a narrow one fits fewer
than N whatever the order.

    python3 gen_reorder.py                      # rewrite both checked-in fixtures
    python3 gen_reorder.py STEM N LO HI         # one fixture: STEM.netlist.json and STEM_ndr.json, gap from y=LO to HI

The gaps of the checked-in fixtures are the constants below; test_gen_reorder.py holds the files to them.
"""
import json
import os
import sys

# reorder, reorder_disabled, softwires: five nets. On this gap the default order strands one net and one reorder pass
# routes all five; so do the gaps 20 either side of it, and up to 640. At 240..580, the gap until the router priced
# vias by resistance and checked a net against itself, 4 of the 120 orders route all five and no promotion reaches one.
REORDER_GAP = (240, 600)
REORDER_REROUTE_GAP = (300, 440)    # reorder_reroute: six nets, and room for fewer in any order

PIN = 32                    # the pin cell is a PIN x PIN square of M1 (PINCELL in m1adj_escape.lef)
PITCH = 120                 # between one net's pin and the next, up the block
MARGIN = 80                 # below the first pin; the block is as much taller than its pins' pitches again
WIDTH = 1400
LEFT, RIGHT = 40, 1308      # the pin columns
WALL = (670, 730)           # the wall's x range
LAYERS = ("M1", "M2", "M3", "M4")
MODULE = "REORDER_CONC_0"


def fixture(nets, gap):
    """(netlist, ndr) for `nets` crossing nets and a wall open from y=gap[0] to y=gap[1]."""
    height = PITCH * nets + 2 * MARGIN
    lo, hi = gap
    if not 0 < lo < hi < height:
        raise ValueError(f"gap {lo}..{hi} is not inside the block's height 0..{height}")

    def pin(side, i, y):
        return {"abstract_template_name": "PINCELL", "concrete_template_name": "PINCELL",
                "fa_map": [{"actual": f"N{i}", "formal": "P"}], "instance_name": f"I_{side}{i}",
                "transformation": {"oX": LEFT if side == "L" else RIGHT, "oY": y, "sX": 1, "sY": 1}}

    instances = []
    for i in range(nets):
        instances.append(pin("L", i, MARGIN + PITCH * i))
        instances.append(pin("R", i, MARGIN + PITCH * (nets - 1 - i)))
    netlist = {
        "global_signals": [],
        "leaves": [{"abstract_name": "PINCELL", "bbox": [0, 0, PIN, PIN], "concrete_name": "PINCELL",
                    "terminals": [{"name": "P", "rect": [0, 0, PIN, PIN]}]}],
        "modules": [{"abstract_name": "REORDER", "bbox": [0, 0, WIDTH, height], "concrete_name": MODULE,
                     "instances": instances, "parameters": [f"N{i}" for i in range(nets)]}],
    }
    wall = [[WALL[0], 0, WALL[1], lo], [WALL[0], hi, WALL[1], height]]
    ndr = [{"module": MODULE, "obstacles": [{"shapes": {layer: wall for layer in LAYERS}}]}]
    return netlist, ndr


def write(stem, nets, gap):
    netlist, ndr = fixture(nets, gap)
    for suffix, data in ((".netlist.json", netlist), ("_ndr.json", ndr)):
        with open(stem + suffix, "w") as f:
            json.dump(data, f, indent=2, sort_keys=True)


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    if len(sys.argv) == 1:
        write(os.path.join(here, "reorder"), 5, REORDER_GAP)
        write(os.path.join(here, "reorder_reroute"), 6, REORDER_REROUTE_GAP)
    elif len(sys.argv) == 5:
        write(sys.argv[1], int(sys.argv[2]), (int(sys.argv[3]), int(sys.argv[4])))
    else:
        sys.exit(__doc__)
