#!/usr/bin/env python3
"""Cross-net shorts on a routed DEF, counting the placed cells' pin shapes as their nets' metal.

usage: check_shorts.py DEF LEF LAYERS
  metal   two nets' shapes overlapping on one layer
  cut     a net's cut overlapping another net's metal on either layer the cut joins (a same-layer check
          cannot see it: the cut and the metal are on different layers, and together they are a short)
Prints one line per short; exit 1 if any. Leaf pins are looked up by pin name, as in check_samenet.py, which
fits a single placed macro (MAGICAL's PLACED); for a LEF of many cells pass an empty LEF and check the routes.
"""
import json, sys
from check_samenet import def_nets, lef_pins


def stacks(path):
    return {a['Layer']: tuple(a['Stack']) for a in json.load(open(path))['Abstraction'] if a.get('Stack')}


def overlap(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def check(nets, stack):
    by = {}
    for net, shapes in nets.items():
        for layer, r in shapes:
            if r[2] > r[0] and r[3] > r[1]:
                by.setdefault(layer, []).append((net, r))
    bad = set()
    for layer, rs in by.items():
        for i, (na, a) in enumerate(rs):
            for nb, b in rs[i + 1:]:
                if na != nb and overlap(a, b):
                    bad.add(f'metal {layer} {min(na, nb)}+{max(na, nb)} {a} {b}')
    for cut, joined in stack.items():
        for na, a in by.get(cut, []):
            for layer in joined:
                for nb, b in by.get(layer, []):
                    if na != nb and overlap(a, b):
                        bad.add(f'cut {cut} of {na} on {nb} {layer} {a} {b}')
    return sorted(bad)


if __name__ == '__main__':
    d, lef, lay = sys.argv[1:4]
    bad = check(def_nets(d, lef_pins(lef)), stacks(lay))
    for b in bad:
        print(b)
    print(f'{len(bad)} short(s)')
    sys.exit(1 if bad else 0)
