#!/usr/bin/env python3
"""Every routed net's metal and the pins it lists must be one conductor.

usage: check_connected.py DEF LEF LAYERS [NET ...]
Takes each net's RECTs from the DEF and the pins its connection list names (the cells' LEF pin shapes, placed
as the DEF's COMPONENTS place them), joins shapes that touch on one layer or a cut and a metal its Stack names,
and counts the pieces that hold a pin. Prints one line per net whose pins fall in more than one piece; exit 1
if any. With NET names only those nets are checked.
"""
import json
import re
import sys
from itertools import combinations


def joins(path):
    out = set()
    for a in json.load(open(path))['Abstraction']:
        for m in a.get('Stack') or []:
            if m:
                out.add(frozenset((a['Layer'], m)))
    return out


def lef_macros(path):
    macros, mac, pin, layer = {}, None, None, None
    for line in open(path):
        w = line.split()
        if not w:
            continue
        if w[0] == 'MACRO':
            mac = macros.setdefault(w[1], {'size': (0, 0), 'pins': {}})
        elif w[0] == 'SIZE' and mac is not None:
            mac['size'] = (float(w[1]), float(w[3]))
        elif w[0] == 'PIN' and mac is not None:
            pin = w[1]
        elif w[0] == 'END' and len(w) > 1 and w[1] == pin:
            pin = None
        elif w[0] == 'OBS':
            pin = None
        elif w[0] == 'LAYER':
            layer = w[1]
        elif w[0] == 'RECT' and pin and mac is not None:
            mac['pins'].setdefault(pin, []).append((layer, tuple(float(v) for v in w[1:5])))
    return macros


def placed(rect, at, orient, size):
    (x0, y0, x1, y1), (x, y), (w, h) = rect, at, size
    fx, fy = orient in ('S', 'FN'), orient in ('S', 'FS')
    xs = sorted((x + (w - x0 if fx else x0), x + (w - x1 if fx else x1)))
    ys = sorted((y + (h - y0 if fy else y0), y + (h - y1 if fy else y1)))
    return (round(xs[0]), round(ys[0]), round(xs[1]), round(ys[1]))


def def_nets(path, macros):
    comps, nets, net, sect = {}, {}, None, None
    for line in open(path):
        s = line.strip()
        if s.startswith('COMPONENTS') or s.startswith('NETS'):
            sect = s.split()[0]
            continue
        if sect == 'COMPONENTS':
            m = re.match(r'- (\S+) (\S+) .*PLACED \( (-?\d+) (-?\d+) \) (\S+)', s)
            if m:
                comps[m.group(1)] = (m.group(2), (int(m.group(3)), int(m.group(4))), m.group(5))
            continue
        if sect != 'NETS':
            continue
        m = re.match(r'- (\S+)$', s)
        if m:
            net = m.group(1)
            nets[net] = ([], [])
            continue
        if net is None:
            continue
        for comp, pin in re.findall(r'\( (\S+) (\S+) \)', s):
            if comp in comps and comps[comp][0] in macros:
                cell, at, orient = comps[comp]
                mac = macros[cell]
                nets[net][1].append([(l, placed(r, at, orient, mac['size'])) for l, r in mac['pins'].get(pin, [])])
        m = re.search(r'RECT (\w+) \( (-?\d+) (-?\d+) \) \( (-?\d+) (-?\d+) \)', s)
        if m:
            nets[net][0].append((m.group(1), tuple(int(v) for v in m.groups()[1:])))
        if s == ';':
            net = None
    return nets


def pieces_with_pins(metal, pins, jn):
    shapes = list(metal) + [s for p in pins for s in p]
    par = list(range(len(shapes)))

    def find(i):
        while par[i] != i:
            par[i] = par[par[i]]
            i = par[i]
        return i
    for i, j in combinations(range(len(shapes)), 2):
        (la, a), (lb, b) = shapes[i], shapes[j]
        if (la == lb or frozenset((la, lb)) in jn) and a[0] <= b[2] and b[0] <= a[2] and a[1] <= b[3] and b[1] <= a[3]:
            par[find(i)] = find(j)
    k = len(metal)
    for p in pins:  # a pin's own shapes are one terminal
        for i in range(k + 1, k + len(p)):
            par[find(i)] = find(k)
        k += len(p)
    k, roots = len(metal), set()
    for p in pins:
        if p:
            roots.add(find(k))
        k += len(p)
    return len(roots)


if __name__ == '__main__':
    d, lef, lay = sys.argv[1:4]
    only = set(sys.argv[4:])
    jn = joins(lay)
    bad = 0
    for net, (metal, pins) in sorted(def_nets(d, lef_macros(lef)).items()):
        if only and net not in only:
            continue
        n = pieces_with_pins(metal, pins, jn)
        if n > 1:
            bad += 1
            print(f'open {net} : its pins are in {n} pieces')
    print(f'{bad} open net(s)')
    sys.exit(1 if bad else 0)
