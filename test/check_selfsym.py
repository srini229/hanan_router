#!/usr/bin/env python3
"""A self-symmetric net's routed metal must be its own mirror image.

usage: check_selfsym.py DEF NET V:<x>|H:<y>
Takes the net's routed RECTs from the DEF (not the cells' pins), merges them
layer by layer and compares each layer with its mirror about the axis (DEF
units). Prints the share of the net's metal that lies on its own mirror; exit
1 unless that is all of it.
"""
import re
import sys
from collections import defaultdict
from shapely.geometry import box
from shapely.ops import unary_union


def net_rects(path, name):
    rects, inside = defaultdict(list), False
    for line in open(path):
        m = re.match(r'\s*- (\S+)\s*$', line)
        if m:
            inside = m.group(1) == name
            continue
        if not inside:
            continue
        m = re.search(r'RECT (\w+) \( (-?\d+) (-?\d+) \) \( (-?\d+) (-?\d+) \)', line)
        if m:
            rects[m.group(1)].append(tuple(int(v) for v in m.groups()[1:]))
        if line.strip() == ';':
            inside = False
    return rects


def main(path, name, axis):
    vert, pos = axis[0] == 'V', float(axis[2:])
    rects = net_rects(path, name)
    total = on = 0.0
    for layer, rs in rects.items():
        mine = unary_union([box(*r) for r in rs])
        if vert:
            mirror = unary_union([box(2 * pos - x1, y0, 2 * pos - x0, y1) for x0, y0, x1, y1 in rs])
        else:
            mirror = unary_union([box(x0, 2 * pos - y1, x1, 2 * pos - y0) for x0, y0, x1, y1 in rs])
        total += mine.area
        on += mine.intersection(mirror).area
    share = on / total if total else 0.0
    print(f"SELFSYM {name} axis={axis} rects={sum(len(v) for v in rects.values())} mirrored={share:.4f}")
    return 0 if total and share > 0.9999 else 1


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:4]))
