#!/usr/bin/env python3
"""A net's reported wirelength must be the centreline length of the metal its DEF draws.

usage: check_wirelength.py DEF LOG NET [NET ...]
Reads each net's RECTs from the DEF and its "WIRELENGTH NET <module> <net> : <n>" line from the router's log.
The DEF draws a wire run as a rectangle its width wide and its centreline plus up to a half width at each end
long, so the metal's centreline is about the sum, over the runs (rectangles at least twice as long as wide), of
length less width; pads and cuts add nothing. Prints one line per net with both numbers and their ratio; exit 1
if a ratio is outside [0.85, 1.2] (a route counted only in part, e.g. the bridges of a crossover without the
mirror pieces they join).
"""
import re
import sys

LO, HI = 0.85, 1.2


def def_metal(path):
    nets, net, sect = {}, None, None
    for line in open(path):
        s = line.strip()
        if s.startswith('NETS') or s.startswith('SPECIALNETS') or s.startswith('END NETS'):
            sect = s.split()[0]
            continue
        if sect != 'NETS':
            continue
        m = re.match(r'- (\S+)$', s)
        if m:
            net = m.group(1)
            nets[net] = []
            continue
        m = re.search(r'RECT (\w+) \( (-?\d+) (-?\d+) \) \( (-?\d+) (-?\d+) \)', s)
        if m and net is not None:
            nets[net].append((m.group(1), tuple(int(v) for v in m.groups()[1:])))
        if s == ';':
            net = None
    return nets


def centreline(rects):
    total = 0
    for _, (x0, y0, x1, y1) in rects:
        w, h = x1 - x0, y1 - y0
        if max(w, h) >= 2 * min(w, h):
            total += max(w, h) - min(w, h)
    return total


if __name__ == '__main__':
    d, log = sys.argv[1:3]
    want = sys.argv[3:]
    wl = {}
    for line in open(log):
        m = re.match(r'WIRELENGTH NET \S+ (\S+) : (\d+)', line)
        if m:
            wl[m.group(1)] = int(m.group(2))
    nets = def_metal(d)
    bad = 0
    for n in want:
        if n not in wl or n not in nets:
            print(f'{n} : no WIRELENGTH line or no DEF net')
            bad += 1
            continue
        g = centreline(nets[n])
        r = wl[n] / g if g else 0.0
        ok = LO <= r <= HI
        bad += not ok
        print(f'{n} : wirelength={wl[n]} drawn={g} ratio={r:.3f}{"" if ok else " OUT OF RANGE"}')
    print(f'{bad} net(s) off their drawn length')
    sys.exit(1 if bad else 0)
