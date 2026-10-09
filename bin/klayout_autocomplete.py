#!/usr/bin/env python3
"""Complete broken nets in a KLayout layout with hanan_router (headless klayout.db, or pya inside KLayout)."""
import argparse
import contextlib
import json
import os
import re
import selectors
import subprocess
import sys
import tempfile
import time

import klayout.db as db

EPS = 1  # dbu; a zero-size probe box never counts as interacting in klayout


_UNIT_R = {}  # layer -> mean sheet resistance, as the last load_layers read it; island_anchor ranks by it
_PITCH = {}   # layer -> pitch in layers.json units, likewise; fill_small_holes sizes by it
_MIN_SPACE = {}   # layer -> MinSpacing in layers.json units, likewise (the spacing rule, if given)
_CUT_SIZE = {}    # via layer -> (WidthX, WidthY) of its cut, likewise


def load_layers(path):
    """(metals, labels, vias, draw_by_name, widths) from a layers.json.

    labels maps a metal to the [(gds, dt), ...] its net-name texts may sit on: the Label datatype (pins;
    Magic makes these LVS ports) and, when given, the Net datatype (sky130 x/23 "<metal>.net": names an
    internal net for these tools without Magic ever reading it)."""
    metals, labels, vias, draw_by_name, widths = {}, {}, [], {}, {}
    with open(path) as f:
        data = json.load(f)
    _UNIT_R.clear()
    _PITCH.clear()
    _MIN_SPACE.clear()
    _CUT_SIZE.clear()
    for e in data.get("Abstraction", []):
        name = e.get("Layer")
        if "Stack" in e and isinstance(e.get("WidthX"), (int, float)) and isinstance(e.get("WidthY"), (int, float)):
            _CUT_SIZE[name] = (e["WidthX"], e["WidthY"])
        if isinstance(e.get("Pitch"), (int, float)):
            _PITCH[name] = e["Pitch"]
        if isinstance(e.get("MinSpacing"), (int, float)):
            _MIN_SPACE[name] = e["MinSpacing"]
        if isinstance(e.get("UnitR"), dict) and "Mean" in e["UnitR"]:
            _UNIT_R[name] = e["UnitR"]["Mean"]
        gno = e.get("GdsLayerNo")
        dt = e.get("GdsDatatype", {})
        if name is None or gno is None or "Draw" not in dt:
            continue
        draw_by_name[name] = (gno, dt["Draw"])
        stack = e.get("Stack")
        if stack and len(stack) == 2 and all(stack):
            vias.append((name, gno, dt["Draw"], stack[0], stack[1]))
        else:
            metals[name] = (gno, dt["Draw"])
            specs = [(gno, dt[k]) for k in ("Label", "Net") if k in dt]
            if specs:
                labels[name] = specs
            if "Width" in e:
                widths[name] = e["Width"]
    return metals, labels, vias, draw_by_name, widths


def _label_specs(labels):
    """(metal, (gds, dt)) for every label datatype of every metal in load_layers' labels."""
    for lname, specs in labels.items():
        for spec in ([specs] if isinstance(specs[0], int) else specs):
            yield lname, spec


def metal_region(layout, cell, layer_spec):
    """Flattened (whole hierarchy, any depth) Region for one (gds, dt) layer."""
    idx = layout.find_layer(*layer_spec)
    if idx is None:
        return db.Region()
    return db.Region(db.RecursiveShapeIterator(layout, cell, idx))


def all_label_hits(layout, cell, layer_spec):
    """[(text, x, y)] for every label on the given (gds, texttype) layer,
    anywhere in the cell's hierarchy, world coordinates."""
    idx = layout.find_layer(*layer_spec)
    if idx is None:
        return []
    hits = []
    it = db.RecursiveShapeIterator(layout, cell, idx)
    while not it.at_end():
        s = it.shape()
        if s.is_text():
            t = s.text
            p = it.trans() * db.Point(t.x, t.y)
            hits.append((s.text_string, p.x, p.y))
        it.next()
    return hits


def label_hits(layout, cell, layer_spec, text):
    """[(x, y)] world positions of every label reading exactly `text`."""
    return [(x, y) for (txt, x, y) in all_label_hits(layout, cell, layer_spec)
            if txt == text]


# Device markers whose metal is the device, not wiring: a sky130 spiral
# inductor (82/24) joins its a, b and centre tap in one coil, so as wiring it
# would make them one net and let a route land on the coil. Metal under these
# joins no net; it stays an obstacle (all_by_layer).
DEVICE_MARKERS = ((82, 24),)


def device_keepout(layout, cell):
    """The DEVICE_MARKERS area: an obstacle on every metal layer -- nothing
    routes over (or under) an inductor; its pins sit outside the marker."""
    out = db.Region()
    for spec in DEVICE_MARKERS:
        out += metal_region(layout, cell, spec)
    return out.merged()


class _Conductors:
    """The layout's conductors: metal polygons joined on one layer by contact and across layers only by a
    via cut of that layer pair. Shapes on different layers that merely overlap in plan view stay apart.
    Metal under a DEVICE_MARKERS shape is no conductor (but in all_by_layer, as an obstacle)."""

    def __init__(self, layout, cell, metals, vias):
        self.all_by_layer = {name: metal_region(layout, cell, spec) for name, spec in metals.items()}
        device = device_keepout(layout, cell)
        self.order = list(metals)
        self.nodes = []                                   # (layer, polygon)
        for name, region in self.all_by_layer.items():
            self.nodes += [(name, p) for p in (region - device if not device.is_empty() else region).merged().each()]
        n_metal = len(self.nodes)
        for vname, gno, dt, _a, _b in vias:
            vr = metal_region(layout, cell, (gno, dt))
            self.nodes += [(vname, p) for p in (vr - device if not device.is_empty() else vr).merged().each()]
        self.cell_size = max(1, round(2.0 / layout.dbu))  # 2 um buckets for the bbox index
        self.grid = {}
        for i, (name, p) in enumerate(self.nodes):
            for key in self._keys(name, p.bbox()):
                self.grid.setdefault(key, []).append(i)
        self.parent = list(range(len(self.nodes)))
        for vname, _g, _d, a, b in vias:
            for i in (i for i, (n, _) in enumerate(self.nodes) if n == vname):
                vr = db.Region(self.nodes[i][1])
                for lay in (a, b):
                    for j in self.near(lay, self.nodes[i][1].bbox()):
                        if not (vr & db.Region(self.nodes[j][1])).is_empty():
                            self._union(i, j)
        self.root_of = [self._find(i) for i in range(len(self.nodes))]
        self.n_metal = n_metal

    def _keys(self, layer, bb):
        s = self.cell_size
        for gx in range(bb.left // s, bb.right // s + 1):
            for gy in range(bb.bottom // s, bb.top // s + 1):
                yield (layer, gx, gy)

    def near(self, layer, bb):
        seen = set()
        for key in self._keys(layer, bb):
            for j in self.grid.get(key, ()):
                if j not in seen and self.nodes[j][1].bbox().overlaps(bb):
                    seen.add(j)
                    yield j

    def _find(self, i):
        while self.parent[i] != i:
            self.parent[i] = self.parent[self.parent[i]]
            i = self.parent[i]
        return i

    def _union(self, i, j):
        ri, rj = self._find(i), self._find(j)
        if ri != rj:
            self.parent[ri] = rj

    def at(self, x, y, layer=None):
        """Roots of the conductors covering (x, y), on `layer` if given, else on any metal, top layer first."""
        probe = db.Box(x - EPS, y - EPS, x + EPS, y + EPS)
        layers = [layer] if layer else list(reversed(self.order))
        out = []
        for lay in layers:
            for j in self.near(lay, probe):
                if not db.Region(self.nodes[j][1]).interacting(db.Region(probe)).is_empty():
                    out.append(self.root_of[j])
        return out

    def touching(self, layer, region):
        """Roots of the conductors on `layer` (a metal or via name) that `region` overlaps."""
        out = set()
        for j in self.near(layer, region.bbox()):
            if not (region & db.Region(self.nodes[j][1])).is_empty():
                out.add(self.root_of[j])
        return out

    def island(self, root):
        """{metal layer: Region} of one conductor."""
        per_layer = {}
        for i in range(self.n_metal):
            if self.root_of[i] == root:
                name, p = self.nodes[i]
                per_layer.setdefault(name, db.Region()).insert(p)
        return per_layer

    def labelled(self, layout, cell, labels, text=None):
        """{root: label text} for every label (or every label reading `text`) that sits on metal of its own
        layer; a label with no metal of its layer under it falls back to any layer at that point."""
        out = {}
        for lname, lspec in _label_specs(labels):
            for (t, x, y) in all_label_hits(layout, cell, lspec):
                if text is not None and t != text:
                    continue
                for r in (self.at(x, y, lname) or self.at(x, y)[:1]):
                    out.setdefault(r, t)
        return out


def net_islands(layout, cell, metals, labels, vias, net_name):
    """Conductor islands carrying a label equal to `net`."""
    cond = _Conductors(layout, cell, metals, vias)
    roots = sorted(cond.labelled(layout, cell, labels, net_name))
    return [cond.island(r) for r in roots], cond.all_by_layer


def conductor_index(layout, cell, metals, vias):
    """The connectivity index the net lookups use, built once for many queries
    (net_name_for_point builds a fresh one per call)."""
    return _Conductors(layout, cell, metals, vias)


def net_name_for_point(layout, cell, metals, labels, vias, x, y):
    """Net label reachable from the island containing (x, y), or None."""
    cond = _Conductors(layout, cell, metals, vias)
    names = cond.labelled(layout, cell, labels)
    for r in cond.at(x, y):
        if r in names:
            return names[r]
    return None


def region_to_um_rects(region, dbu):
    """Region as [[x0,y0,x1,y1], ...] in microns; holes are split into rectangles."""
    return [[b.left * dbu, b.bottom * dbu, b.right * dbu, b.top * dbu]
            for p in region.decompose_trapezoids_to_region().each() for b in [p.bbox()]]


def island_anchor(per_layer, widths, unit_r=None):
    """(layer, box): a wire-width rectangle on metal of the island, on its largest routing layer.

    A layer ten times more resistive than the island's best one (a device's local interconnect) is used only
    when nothing else is there, and the box sits inside the largest rectangle of that layer's metal."""
    unit_r = unit_r if unit_r is not None else _UNIT_R
    best = min((unit_r.get(n, 0) for n in per_layer), default=0)
    usable = {n: r for n, r in per_layer.items() if not best or unit_r.get(n, best) < 10 * best} or per_layer
    lname, region = max(usable.items(), key=lambda kv: kv[1].area())
    box = max((p.bbox() for p in region.merged().decompose_trapezoids_to_region().each()),
              key=lambda b: b.area())
    w = widths.get(lname, box.width())
    size = max(1, min(w, box.width(), box.height()))
    cx, cy = box.center().x, box.center().y
    anchor = db.Box(cx - size // 2, cy - size // 2,
                     cx - size // 2 + size, cy - size // 2 + size)
    return lname, anchor


def _frag_macro(macro, per_layer, widths_layout_units, to_router_units, uu):
    """(LEF text, placement leaf, (oX, oY)) for one island as a pin macro.

    The pin is the island's whole metal on every layer the anchor rule would use, the anchor rect first, so the
    router knows all of its own pin when it keeps same-net spacing instead of only a wire-width box inside it."""
    lname, anchor = island_anchor(per_layer, widths_layout_units)
    best = min((_UNIT_R.get(n, 0) for n in per_layer), default=0)
    layers = [n for n in per_layer if not best or _UNIT_R.get(n, best) < 10 * best] or [lname]
    shapes = [(lname, anchor)] + [(n, p.bbox()) for n in layers
                                  for p in per_layer[n].merged().decompose_trapezoids_to_region().each()]
    left = min(b.left for _, b in shapes); bottom = min(b.bottom for _, b in shapes)
    right = max(b.right for _, b in shapes); top = max(b.top for _, b in shapes)
    w, h = to_router_units(anchor.width()), to_router_units(anchor.height())
    margin = max(w, h, 1)          # room for an escape point off the pin
    ox, oy = to_router_units(left) - margin, to_router_units(bottom) - margin
    mw, mh = to_router_units(right) - ox + margin, to_router_units(top) - oy + margin
    rel = lambda b: (to_router_units(b.left) - ox, to_router_units(b.bottom) - oy,
                     to_router_units(b.right) - ox, to_router_units(b.top) - oy)
    port = ''.join(f"      LAYER {n} ;\n        RECT {' '.join(map(str, rel(b)))} ;\n" for n, b in shapes)
    lef = (f"MACRO {macro}\n  CLASS BLOCK ;\n  ORIGIN 0 0 ;\n"
           f"  UNITS\n    DATABASE MICRONS UNITS {uu} ;\n  END UNITS\n"
           f"  SIZE {mw} BY {mh} ;\n"
           f"  PIN P\n    DIRECTION INOUT ;\n    PORT\n{port}    END\n  END P\nEND {macro}\n")
    leaf = {"abstract_name": macro, "concrete_name": macro, "bbox": [0, 0, mw, mh],
            "terminals": [{"name": "P", "rect": list(rel(anchor))}]}
    return lef, leaf, (ox, oy)


def via_obstacles(layout, cell, vias, work_area):
    """{via layer name: Region} of every existing cut in the work area -- the
    narrow multi-finger FET straps put via1 inside cells, and the router
    (which only saw metal obstacles) dropped its own via1 50 nm from one
    (via.2, 0.17 um). All of them, own-net ones included: cut spacing holds
    within a net too, and the router reaches pins through metal, not cuts."""
    out = {}
    for vname, gno, dt, _a, _b in vias:
        r = metal_region(layout, cell, (gno, dt)) & work_area
        if not r.is_empty():
            out[vname] = r
    return out


def build_router_inputs(work_dir, net_name, islands, obstacles_by_layer,
                         layout_dbu, uu, bbox_um, widths, virtual_pins_um=None,
                         corridor_topology_um=None, corridor_pitch=None,
                         corridor_guide_weight=None):
    """Write placement.json, LEF and NDR that make one net's islands pins of one net."""
    to_router_units = lambda v: round(v * layout_dbu * uu)
    # widths are in layers.json units (microns * uu); convert to layout dbu
    widths_layout_units = {name: w / uu / layout_dbu for name, w in widths.items()}

    leaves, instances, lef_macros = [], [], []
    for i, per_layer in enumerate(islands):
        macro = f"FRAG{i}"
        lef, leaf, (ox, oy) = _frag_macro(macro, per_layer, widths_layout_units, to_router_units, uu)
        lef_macros.append(lef)
        leaves.append(leaf)
        instances.append({
            "abstract_template_name": macro, "concrete_template_name": macro,
            "fa_map": [{"actual": net_name, "formal": "P"}],
            "instance_name": f"I_{i}",
            "transformation": {"oX": ox, "oY": oy, "sX": 1, "sY": 1},
        })

    placement = {
        "global_signals": [],
        "leaves": leaves,
        "modules": [{
            "abstract_name": "TOP", "concrete_name": "TOP_CONC_0",
            "bbox": [round(v * uu) for v in bbox_um],  # bbox_um is already microns
            "instances": instances, "parameters": [],
        }],
    }
    obstacle_shapes = {lname: region_to_um_rects(region, layout_dbu)
                        for lname, region in obstacles_by_layer.items()
                        if not region.is_empty()}
    ndr = [{
        "module": "TOP_CONC_0",
        "obstacles": [{"shapes": obstacle_shapes}] if obstacle_shapes else [],
    }]
    if virtual_pins_um or corridor_topology_um or corridor_pitch or corridor_guide_weight:
        net_entry = {"name": net_name}
        if virtual_pins_um:
            net_entry["virtual_pins"] = [{lname: [list(r) for r in rects]}
                                          for lname, rects in virtual_pins_um.items()]
        if corridor_topology_um:
            net_entry["corridor_topology"] = [list(p) for p in corridor_topology_um]
        if corridor_pitch:
            net_entry["corridor_pitch"] = corridor_pitch
        if corridor_guide_weight:
            net_entry["corridor_guide_weight"] = corridor_guide_weight
        ndr[0]["nets"] = [net_entry]

    placement_path = os.path.join(work_dir, "autocomplete.netlist.json")
    ndr_path = os.path.join(work_dir, "autocomplete_ndr.json")
    lef_path = os.path.join(work_dir, "autocomplete.lef")
    with open(placement_path, "w") as f:
        json.dump(placement, f, indent=2)
    with open(ndr_path, "w") as f:
        json.dump(ndr, f, indent=2)
    with open(lef_path, "w") as f:
        f.write("\n".join(lef_macros) + "\n")
    return placement_path, ndr_path, lef_path


def build_router_inputs_multi(work_dir, nets, obstacles_by_layer, layout_dbu,
                               uu, bbox_um, widths, corridor_pitch=None,
                               corridor_guide_weight=None, symmetric_nets=None,
                               self_symmetric_nets=None):
    """build_router_inputs for several nets in one router pass.
    `symmetric_nets` ([(net1, net2), ...]) become the module's NDR
    symmetric_nets: the router routes net1, then net2 as its mirror image
    (axis from the two nets' pins). `self_symmetric_nets` ([(net, "V"|"H",
    axis um or None), ...]) become NDR self_symmetric_nets: each net's metal
    is its own mirror image (axis None: the router takes its pins' centre)."""
    to_router_units = lambda v: round(v * layout_dbu * uu)
    widths_layout_units = {name: w / uu / layout_dbu for name, w in widths.items()}

    leaves, instances, lef_macros, ndr_nets = [], [], [], []
    for ni, (net_name, islands, corridor_topology_um) in enumerate(nets):
        for i, per_layer in enumerate(islands):
            macro = f"FRAG{ni}_{i}"
            lef, leaf, (ox, oy) = _frag_macro(macro, per_layer, widths_layout_units, to_router_units, uu)
            lef_macros.append(lef)
            leaves.append(leaf)
            instances.append({
                "abstract_template_name": macro, "concrete_template_name": macro,
                "fa_map": [{"actual": net_name, "formal": "P"}],
                "instance_name": f"I_{ni}_{i}",
                "transformation": {"oX": ox, "oY": oy, "sX": 1, "sY": 1},
            })
        if corridor_topology_um or corridor_pitch or corridor_guide_weight:
            net_entry = {"name": net_name}
            if corridor_topology_um:
                net_entry["corridor_topology"] = [list(p) for p in corridor_topology_um]
            if corridor_pitch:
                net_entry["corridor_pitch"] = corridor_pitch
            if corridor_guide_weight:
                net_entry["corridor_guide_weight"] = corridor_guide_weight
            ndr_nets.append(net_entry)

    placement = {
        "global_signals": [],
        "leaves": leaves,
        "modules": [{
            "abstract_name": "TOP", "concrete_name": "TOP_CONC_0",
            "bbox": [round(v * uu) for v in bbox_um],
            "instances": instances, "parameters": [],
        }],
    }
    obstacle_shapes = {lname: region_to_um_rects(region, layout_dbu)
                        for lname, region in obstacles_by_layer.items()
                        if not region.is_empty()}
    ndr = [{
        "module": "TOP_CONC_0",
        "obstacles": [{"shapes": obstacle_shapes}] if obstacle_shapes else [],
    }]
    if ndr_nets:
        ndr[0]["nets"] = ndr_nets
    routed = {n for n, _islands, _c in nets}
    pairs = [[a, b] for a, b in (symmetric_nets or ()) if a in routed and b in routed and a != b]
    if pairs:
        ndr[0]["symmetric_nets"] = pairs
    selfs = [[n] + ([{axis: pos}] if pos is not None else [])
             for n, axis, pos in (self_symmetric_nets or ()) if n in routed]
    if selfs:
        ndr[0]["self_symmetric_nets"] = selfs

    placement_path = os.path.join(work_dir, "autocomplete.netlist.json")
    ndr_path = os.path.join(work_dir, "autocomplete_ndr.json")
    lef_path = os.path.join(work_dir, "autocomplete.lef")
    with open(placement_path, "w") as f:
        json.dump(placement, f, indent=2)
    with open(ndr_path, "w") as f:
        json.dump(ndr, f, indent=2)
    with open(lef_path, "w") as f:
        f.write("\n".join(lef_macros) + "\n")
    return placement_path, ndr_path, lef_path


def say(msg, prefix="route"):
    """Each non-blank line of `msg` on stdout as "<prefix>: <line>", flushed:
    the Arjita launcher's KLayout tab shows KLayout's stdout live.  Never
    raises -- a closed or broken stdout must not stop a route."""
    try:
        for line in str(msg).splitlines():
            if line.strip():
                print(f"{prefix}: {line}", flush=True)
    except Exception:  # noqa: BLE001 -- BrokenPipe, a closed file (ValueError), ...
        pass


def _say_router(line):
    say(line, "hanan_router")


class _Lines:
    """Complete text lines out of a byte stream fed in pieces."""

    def __init__(self):
        self.part = b""

    def feed(self, data):
        *lines, self.part = (self.part + data).split(b"\n")
        return [l.rstrip(b"\r").decode("utf-8", "replace") for l in lines]

    def rest(self):
        part, self.part = self.part, b""
        return [part.rstrip(b"\r").decode("utf-8", "replace")] if part else []


class _Tail(_Lines):
    """New lines of a log file the router writes (it need not exist yet)."""

    def __init__(self, path):
        super().__init__()
        self.path, self.pos = path, 0

    def read(self, final=False):
        try:
            with open(self.path, "rb") as f:
                f.seek(0, os.SEEK_END)
                if f.tell() < self.pos:            # truncated (re-opened): from the top
                    self.pos, self.part = 0, b""
                f.seek(self.pos)
                data = f.read()
        except OSError:
            data = b""
        self.pos += len(data)
        return self.feed(data) + (self.rest() if final else [])


VERBOSE_ENV = "HANAN_VERBOSE"         # the router's log level: 0 results (default) .. 3 everything
ROUTE_LOG_DIR_ENV = "HANAN_ROUTE_LOG_DIR"
ROUTE_LOGS_KEPT = 50                  # per log folder, newest first; older ones are deleted


def route_log_dir(layout_path=None):
    """The folder each router run's full log is kept in: $HANAN_ROUTE_LOG_DIR
    when set; else next to the layout file -- <its folder>/route_logs when that
    folder is already inside an arjita_work tree, <its folder>/arjita_work/
    route_logs otherwise; else (an unsaved layout) ~/.cache/hanan_router/logs
    ($XDG_CACHE_HOME honoured)."""
    env = os.environ.get(ROUTE_LOG_DIR_ENV)
    if env:
        return env
    if layout_path:
        d = os.path.dirname(os.path.abspath(layout_path))
        if "arjita_work" in d.split(os.sep):
            return os.path.join(d, "route_logs")
        return os.path.join(d, "arjita_work", "route_logs")
    return _cache_log_dir()


def _cache_log_dir():
    cache = os.environ.get("XDG_CACHE_HOME") or os.path.join(os.path.expanduser("~"), ".cache")
    return os.path.join(cache, "hanan_router", "logs")


def _read_text(path):
    try:
        with open(path, errors="replace") as f:
            return f.read()
    except OSError:
        return ""


def keep_router_log(work_dir, log_dir, tag, extra=""):
    """Copy a run's route.log (and err.log, and `extra`: what the router printed
    on its own stdout/stderr, if anything) out of `work_dir`, which may be a
    temporary folder, to <log_dir>/<YYYYmmdd-HHMMSS>-<tag>.log; return that
    path, or None when no folder could take it.  A folder that cannot be
    written falls back to the cache folder; the oldest logs beyond
    ROUTE_LOGS_KEPT are deleted."""
    tag = re.sub(r"[^A-Za-z0-9_.+-]+", "_", tag or "route").strip("._") or "route"
    text = _read_text(os.path.join(work_dir, "route.log"))
    for title, part in (("err.log", _read_text(os.path.join(work_dir, "err.log"))),
                        ("router stdout/stderr", extra)):
        if part:
            text += ("" if not text or text.endswith("\n") else "\n") + f"----- {title} -----\n" + part
    stamp = time.strftime("%Y%m%d-%H%M%S")
    for d in dict.fromkeys([log_dir, _cache_log_dir()]):
        try:
            os.makedirs(d, exist_ok=True)
            n = 1
            while True:
                path = os.path.join(d, f"{stamp}-{tag}" + (f"-{n}" if n > 1 else "") + ".log")
                try:
                    with open(path, "x") as f:     # never another run's log
                        f.write(text)
                    break
                except FileExistsError:
                    n += 1
        except OSError:
            continue
        _prune_logs(d)
        return path
    return None


def _prune_logs(d):
    try:
        logs = sorted((e for e in os.scandir(d)
                       if e.is_file() and re.match(r"\d{8}-\d{6}-.*\.log$", e.name)),
                      key=lambda e: e.stat().st_mtime, reverse=True)
        for e in logs[ROUTE_LOGS_KEPT:]:
            os.remove(e.path)
    except OSError:
        pass


class RouterRun(tuple):
    """run_router's (exit code, log, routed DEF path, debug LEF path), and in
    .log_path where the run's full log was kept (None if it could not be)."""

    def __new__(cls, items, log_path=None):
        self = super().__new__(cls, items)
        self.log_path = log_path
        return self


def run_router(router_bin, layers_json, placement_path, lef_path, ndr_path,
               work_dir, uu, net_name, rsmt=True, echo=None, verbose=None,
               log_dir=None, log_tag=None):
    """Run hanan_router on the inputs in `work`; return a RouterRun: (exit
    code, log, routed DEF path, debug LEF path), and .log_path.  The router
    writes its log to route.log and err.log in `work_dir` (and a little to its
    stdout/stderr): every line of the three is passed to `echo` as it comes
    (default: printed as "hanan_router: <line>", for the launcher's KLayout
    tab) and the log is all of them, in that order.

    The router logs at level $HANAN_VERBOSE (`verbose`, when given, wins): 0,
    the default, is the results only -- what was routed, what was left open,
    shorts, DRC, the summary; 1 adds per-net and per-attempt detail, 2 and 3
    more still.  Whatever the level, route.log and err.log are kept after the
    run (keep_router_log, into `log_dir`, default route_log_dir()) and one
    "route: full router log: <path>" line says where."""
    out_dir = os.path.join(work_dir, "route_out")
    os.makedirs(out_dir, exist_ok=True)
    cmd = [router_bin, "-d", layers_json, "-p", placement_path,
           "-l", lef_path, "-uu", str(uu), "-ndr", ndr_path, "-o", out_dir]
    if rsmt:
        cmd.append("-rsmt")
    env = dict(os.environ, HANAN_DEBUG_NET=net_name)
    if verbose is not None:
        env[VERBOSE_ENV] = str(verbose)
    echo = echo or _say_router
    tails = [_Tail(os.path.join(work_dir, name)) for name in ("route.log", "err.log")]
    for t in tails:                                # an earlier run's log is not this one's
        try:
            os.remove(t.path)
        except OSError:
            pass
    log, piped = [], []

    def emit(lines, pipe=False):
        for line in lines:
            log.append(line + "\n")
            if pipe:
                piped.append(line + "\n")
            try:
                echo(line)
            except Exception:  # noqa: BLE001 -- echoing never fails the route
                pass

    pipe = _Lines()
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         stdin=subprocess.DEVNULL, cwd=work_dir, env=env)
    try:
        with selectors.DefaultSelector() as sel:
            sel.register(p.stdout, selectors.EVENT_READ)
            pipe_open = True
            while pipe_open or p.poll() is None:
                if pipe_open:
                    if sel.select(timeout=0.2):
                        data = os.read(p.stdout.fileno(), 65536)
                        if data:
                            emit(pipe.feed(data), pipe=True)
                        else:
                            sel.unregister(p.stdout)
                            pipe_open = False
                else:
                    try:
                        p.wait(timeout=0.2)
                    except subprocess.TimeoutExpired:
                        pass
                for t in tails:
                    emit(t.read())
        p.wait()
        emit(pipe.rest(), pipe=True)
        for t in tails:
            emit(t.read(final=True))
    finally:
        if p.poll() is None:                       # interrupted: never leave the router running
            p.kill()
            p.wait()
        p.stdout.close()
        # kept even when interrupted: the temp work dir takes route.log with it
        log_path = keep_router_log(work_dir, log_dir or route_log_dir(), log_tag or net_name,
                                   "".join(piped))
        if log_path:
            say(f"full router log: {log_path}")
    routed_def = os.path.join(out_dir, "TOP_CONC_0.def")
    debug_lef = os.path.join(work_dir, f"net_TOP_CONC_0_{net_name}.lef")
    return RouterRun((p.returncode, "".join(log), routed_def, debug_lef), log_path)


def result_line(net, r):
    """One line for a net's routing result."""
    st = r.get("status")
    if st == "completed":
        return (f"{net}: completed ({r.get('islands_before', '?')} pieces -> 1, "
                f"{r.get('shapes_inserted', 0)} shape(s) added)")
    if st == "still_broken":
        return (f"{net}: still broken ({r.get('islands_before', '?')} pieces -> "
                f"{r.get('islands_after', '?')}, {r.get('shapes_inserted', 0)} shape(s) added)")
    if st == "route_failed":                       # its log was streamed live
        return f"{net} failed (see hanan_router lines above)"
    if st == "already_connected":
        return f"{net}: already connected"
    if st == "not_found":
        return f"{net}: not found (no net-name label)"
    return f"{net}: {st}"


def result_lines(results):
    """result_line for every net in a complete_net(s)_on_layout result (its
    "layout" and "log" entries are not nets)."""
    return [result_line(net, r) for net, r in results.items()
            if isinstance(r, dict) and "status" in r]


def def_net_rects(def_path, net_name):
    """[(layer, x0, y0, x1, y1)] (dbu) for one net's RECT entries in a
    routed DEF -- vias included, so a bridging cut gets painted too."""
    out, innets, net = [], False, None
    with open(def_path, errors="ignore") as f:
        for line in f:
            if line.startswith("NETS"):
                innets = True
                continue
            if line.startswith("END NETS"):
                break
            if not innets:
                continue
            m = re.match(r"\s*- (\S+)", line)
            if m:
                net = m.group(1)
                continue
            m = re.match(r"\s*\+ RECT (\w+) \( (-?\d+) (-?\d+) \) \( (-?\d+) (-?\d+) \)", line)
            if m and net == net_name:
                v = [int(x) for x in m.groups()[1:]]
                out.append((m.group(1), *v))
    return out


USER_CORRIDOR_LAYER = (997, 0)  # hand-drawn corridor; 998/999 are the router's own

WAYPOINT_LAYER = (996, 0)  # hand-drawn ordered path of waypoints


def read_all_waypoint_paths(layout, cell, layer_spec=WAYPOINT_LAYER):
    """Every Path on `layer_spec` in `cell`, as lists of world points in click order."""
    idx = layout.find_layer(*layer_spec)
    if idx is None:
        return []
    trans = db.Trans()
    out = []
    for s in cell.shapes(idx).each():
        if not s.is_path():
            continue
        out.append([((trans * p).x, (trans * p).y) for p in s.path.each_point()])
    return out


def nearest_waypoint_path(layout, cell, islands, layer_spec=WAYPOINT_LAYER):
    """The drawn Path nearest to `islands`, or [] if none."""
    paths = read_all_waypoint_paths(layout, cell, layer_spec)
    if not paths:
        return []
    centers = []
    for island in islands:
        for region in island.values():
            b = region.bbox()
            centers.append(((b.left + b.right) / 2, (b.bottom + b.top) / 2))
    if not centers:
        return paths[0]
    def dist(path):
        return min(abs(px - cx) + abs(py - cy) for (px, py) in path for (cx, cy) in centers)
    return min(paths, key=dist)


def read_waypoints(layout, cell, layer_spec=WAYPOINT_LAYER):
    """The first Path on `layer_spec` in `cell`, as world points in click order."""
    paths = read_all_waypoint_paths(layout, cell, layer_spec)
    return paths[0] if paths else []


def user_corridor_region(layout, cell, layer_spec=USER_CORRIDOR_LAYER):
    """Everything drawn on `layer_spec`, merged, as a Region."""
    idx = layout.find_layer(*layer_spec)
    if idx is None:
        return db.Region()
    r = db.Region(db.RecursiveShapeIterator(layout, cell, idx))
    r.merge()
    return r


CORRIDOR_LAYER = (999, 0)  # not used by any real sky130 (or other) layers.json
                            # layer number seen so far -- purely a debug
                            # visualization layer, never a routable one.
CORRIDOR_WALL_LAYER = (998, 0)  # -rsmt corridor wall keepouts


def lef_obs_layer_rects(lef_path, layer_name):
    """[(x0, y0, x1, y1)] in microns for one OBS layer of a router-written LEF."""
    if not os.path.exists(lef_path):
        return []
    with open(lef_path, errors="ignore") as f:
        text = f.read()
    m = re.search(r"\n    OBS\n(.*?)\n    END\n", text, re.S)
    if not m:
        return []
    out, layer = [], None
    for line in m.group(1).splitlines():
        lm = re.match(r"\s*LAYER (\S+) ;", line)
        if lm:
            layer = lm.group(1)
            continue
        rm = re.match(r"\s*RECT (\S+) (\S+) (\S+) (\S+) ;", line)
        if rm and layer == layer_name:
            out.append(tuple(float(v) for v in rm.groups()))
    return out


def paint_corridor_walls(layout, cell, hier_lef_path, net_name, dbu,
                          layer_spec=CORRIDOR_WALL_LAYER):
    """Paint the -rsmt corridor walls the router used onto a debug layer."""
    idx = layout.layer(*layer_spec)
    inserted = 0
    for x0, y0, x1, y1 in lef_obs_layer_rects(hier_lef_path, f"RSMT_{net_name}"):
        box = db.Box(round(x0 / dbu), round(y0 / dbu),
                      round(x1 / dbu), round(y1 / dbu))
        cell.shapes(idx).insert(box)
        inserted += 1
    return inserted


def paint_rsmt_corridor(layout, cell, def_path, net_name, dbu,
                         layer_spec=CORRIDOR_LAYER):
    """Paint the -rsmt corridor bands for `net_name` onto a debug layer."""
    idx = layout.layer(*layer_spec)
    scale = (1.0 / dbu) / layout.dbu
    inserted = 0
    for _layer_name, x0, y0, x1, y1 in def_net_rects(def_path, f"{net_name}_RSMT_CORRIDOR"):
        box = db.Box(round(x0 * scale), round(y0 * scale),
                      round(x1 * scale), round(y1 * scale))
        cell.shapes(idx).insert(box)
        inserted += 1
    return inserted


MIN_HOLE_UM2 = 0.14  # sky130's minimum met1/met2 enclosed area; larger layers scale it by pitch


def min_spaces(widths, uu=1000):
    """{layer: min same-layer spacing in layers.json units}: the layer's
    MinSpacing -- the rule, which the router also packs to -- else pitch -
    width, never below the width, as a conservative stand-in (sky130 M1: 200
    vs the 140 rule). With the router at MinSpacing, the stand-in made the
    notch fill bridge gaps the router left legally."""
    return {l: (_MIN_SPACE[l] if l in _MIN_SPACE else max(_PITCH.get(l, 0) - w, w))
            for l, w in widths.items()}


NOTCH_FILL_PASSES = 4


def fill_notches(layout, cell, per_layer, draw_by_name, min_space, uu=1000, net_name=None, grid_um=None):
    """Fill gaps narrower than the layer's min spacing inside one net's own
    metal (`per_layer`: {layer: Region} of the net's connected island);
    return how many fill rects were added.

    A routed jog that stops just short of the same net's pin pad leaves a
    notch the spacing rule flags even within a net (m1.2: a 25 nm gap on
    strong_arm_latch's VSS). The fill is the edge pair's own area, snapped
    outward to the manufacturing grid and tagged as this net's routing.
    A fill can leave a new notch against the metal beside it (strong_arm_latch's
    OUTP M2: three after one pass, m2.2 flagged 80 nm), so it repeats until a
    pass adds nothing, up to NOTCH_FILL_PASSES."""
    grid = max(1, round((grid_um or MFG_GRID_UM) / layout.dbu))
    scale = (1.0 / uu) / layout.dbu
    added = 0
    for lname, region in per_layer.items():
        spec = draw_by_name.get(lname)
        sp = round(min_space.get(lname, 0) * scale)
        if spec is None or sp <= 0:
            continue
        idx = layout.layer(*spec)
        metal = region.dup()
        for _ in range(NOTCH_FILL_PASSES):
            boxes = []
            for ep in metal.merged().space_check(sp).each():
                b = ep.polygon(0).bbox()
                boxes.append(db.Box(*legalize_rect(b.left, b.bottom, b.right, b.top, 0, grid)))
            for box in boxes:
                shape = cell.shapes(idx).insert(box)
                if net_name is not None:
                    shape.set_property(ROUTE_NET_PROP, net_name)
                metal.insert(box)
            added += len(boxes)
            if not boxes:
                break
    return added


def fill_necks(layout, cell, per_layer, draw_by_name, min_width, uu=1000, net_name=None, grid_um=None):
    """Widen every place one net's own metal is narrower than the layer's
    min width (`min_width`: {layer: width in layers.json units}); return how
    many fill rects were added. Two routed pieces meeting over less than a
    wire width leave such a neck (m2.1 flagged 70 nm where a jog met a via
    pad). The fill is the edge pair's box grown to the min width about its
    centre, snapped outward to the grid, tagged as this net's routing;
    repeated until a pass adds nothing (NOTCH_FILL_PASSES)."""
    grid = max(1, round((grid_um or MFG_GRID_UM) / layout.dbu))
    scale = (1.0 / uu) / layout.dbu
    added = 0
    for lname, region in per_layer.items():
        spec = draw_by_name.get(lname)
        w = round(min_width.get(lname, 0) * scale)
        if spec is None or w <= 0:
            continue
        idx = layout.layer(*spec)
        metal = region.dup()
        for _ in range(NOTCH_FILL_PASSES):
            boxes = []
            for ep in metal.merged().width_check(w).each():
                b = ep.polygon(0).bbox()
                boxes.append(db.Box(*legalize_rect(b.left, b.bottom, b.right, b.top, w, grid)))
            for box in boxes:
                shape = cell.shapes(idx).insert(box)
                if net_name is not None:
                    shape.set_property(ROUTE_NET_PROP, net_name)
                metal.insert(box)
            added += len(boxes)
            if not boxes:
                break
    return added


def close_net_gaps(layout, cell, metals, labels, vias, net_name, island, draw_by_name, all_by_layer,
                   widths, uu=1000, min_areas=None):
    """After routing one net (its single `island`): fill its small enclosed
    holes, then alternately its notches (narrower than min spacing) and
    necks (narrower than min width), re-reading the net's metal each time --
    one kind of fill can leave the other (a notch fill met a via pad over
    70 nm on an LDO's TAIL: m2.1) -- and pieces under their layer's min area
    (`min_areas`, load_min_areas) grown. Returns how many fill rects were added."""
    added = fill_small_holes(layout, cell, island, draw_by_name, all_by_layer, uu, net_name=net_name)
    for _ in range(NOTCH_FILL_PASSES):
        isl, _layers = net_islands(layout, cell, metals, labels, vias, net_name)
        if len(isl) != 1:
            break
        n = fill_notches(layout, cell, isl[0], draw_by_name, min_spaces(widths), uu, net_name=net_name)
        isl, layers_now = net_islands(layout, cell, metals, labels, vias, net_name)
        if len(isl) == 1:
            n += fill_necks(layout, cell, isl[0], draw_by_name, widths, uu, net_name=net_name)
        if min_areas and len(isl) == 1:
            isl, layers_now = net_islands(layout, cell, metals, labels, vias, net_name)
            foreign = {l: (layers_now.get(l, db.Region()) - own).merged() for l, own in isl[0].items()}
            n += fill_min_area(layout, cell, isl[0], draw_by_name, min_areas, foreign, min_spaces(widths),
                               uu, net_name=net_name)
        added += n
        if not n:
            break
    return added


def load_min_areas(layers_json):
    """{metal layer: min area (layers.json units squared)} from its MinArea
    entries (sky130: met3 0.24 um2 -> 240000); layers without one are left out."""
    with open(layers_json) as f:
        data = json.load(f)
    return {a["Layer"]: a["MinArea"] for a in data.get("Abstraction", []) if "MinArea" in a}


def fill_min_area(layout, cell, per_layer, draw_by_name, min_area, foreign_by_layer, min_space,
                  uu=1000, net_name=None, grid_um=None):
    """Grow every piece of one net's metal smaller than its layer's min area
    (`min_area`: {layer: area}) to that area; return how many were grown. A
    via pad alone on a layer is the usual case (strong_arm_latch's CLK through
    met3: 0.13 um2 against 0.24, m3.6). Tried in turn: stretched along x, along
    y (both centred), squared up -- the first that keeps `min_space` from
    `foreign_by_layer` (other nets' metal) wins; none: left as it is."""
    grid = max(1, round((grid_um or MFG_GRID_UM) / layout.dbu))
    scale = (1.0 / uu) / layout.dbu
    snap_dn = lambda v: int((v // grid) * grid)
    snap_up = lambda v: int(-((-v) // grid) * grid)
    grown = 0
    for lname, region in per_layer.items():
        spec = draw_by_name.get(lname)
        area = min_area.get(lname, 0) * scale * scale
        if spec is None or area <= 0:
            continue
        sp = round(min_space.get(lname, 0) * scale)
        foreign = foreign_by_layer.get(lname, db.Region())
        keep_out = foreign.sized(sp) if sp > 0 else foreign
        idx = layout.layer(*spec)
        for poly in region.merged().each():
            if poly.area() >= area:
                continue
            b = poly.bbox()
            w, h = b.width(), b.height()
            cx2, cy2 = b.left + b.right, b.bottom + b.top          # twice the centre
            side = max(w, h, area ** 0.5)
            want = [(area / h, h), (w, area / w), (side, side)]
            for ww, hh in want:
                ww, hh = max(ww, w), max(hh, h)
                box = db.Box(snap_dn((cx2 - ww) / 2), snap_dn((cy2 - hh) / 2),
                             snap_up((cx2 + ww) / 2), snap_up((cy2 + hh) / 2))
                if box.area() < area or not (db.Region(box) & keep_out).is_empty():
                    continue
                shape = cell.shapes(idx).insert(box)
                if net_name is not None:
                    shape.set_property(ROUTE_NET_PROP, net_name)
                grown += 1
                break
    return grown


def fill_small_holes(layout, cell, per_layer, draw_by_name, all_by_layer, uu=1000,
                     net_name=None):
    """Fill the holes a completed net's own metal encloses, when small and empty; return how many.

    A route that joins its own metal twice can close a ring whose hole is under the minimum enclosed area.
    A hole is filled when it is smaller than max(MIN_HOLE_UM2, 2 pitch^2) on its layer and holds no metal of
    that layer, so the fill can neither short nor narrow a spacing."""
    filled = 0
    um2 = 1.0 / (layout.dbu * layout.dbu)
    for lname, region in per_layer.items():
        spec = draw_by_name.get(lname)
        if spec is None:
            continue
        pitch_um = _PITCH.get(lname, 0) / uu
        limit = max(MIN_HOLE_UM2, 2 * pitch_um * pitch_um) * um2
        others = all_by_layer.get(lname, db.Region())
        idx = layout.layer(*spec)
        for poly in region.merged().each():
            for h in range(poly.holes()):
                hole = db.Polygon([p for p in poly.each_point_hole(h)])
                if hole.area() >= limit or not (others & db.Region(hole)).is_empty():
                    continue
                fill = cell.shapes(idx).insert(hole)
                if net_name is not None:
                    fill.set_property(ROUTE_NET_PROP, net_name)
                filled += 1
    return filled


# GDS property attribute (an integer, as GDS's PROPATTR requires, so the tag
# survives a save/reload) carried by every shape the router paints, valued
# with the net it was routed for. rip_up_net() removes exactly these, never
# device pins, power-grid straps, or another net's wires -- even when a
# short has merged two nets' metal into one connected island.
ROUTE_NET_PROP = 101
# Where a tagged shape came from: "hand" (tag_hand_wiring) or "pwr_grid"
# (the Generate Power Grid macro). Router-painted shapes carry no origin.
PROP_ORIGIN = 102


MFG_GRID_UM = 0.005   # sky130 manufacturing grid (x.1b OFFGRID in sky130B_mr.drc)


def legalize_rect(x0, y0, x1, y1, min_w, grid):
    """(x0, y0, x1, y1) widened about its centre to at least `min_w` in each
    dimension, then snapped OUTWARD onto `grid` (all in dbu). Router output
    can land off the manufacturing grid and leave sub-minimum jogs."""
    for lo, hi in ((0, 2), (1, 3)):
        r = [x0, y0, x1, y1]
        if r[hi] - r[lo] < min_w:
            c2 = r[lo] + r[hi]
            r[lo], r[hi] = (c2 - min_w) / 2.0, (c2 + min_w) / 2.0
        x0, y0, x1, y1 = r
    snap_dn = lambda v: int((v // grid) * grid)
    snap_up = lambda v: int(-((-v) // grid) * grid)
    return snap_dn(x0), snap_dn(y0), snap_up(x1), snap_up(y1)


def cut_sizes():
    """{via layer: (cut width x, y)} as the last load_layers read them."""
    return dict(_CUT_SIZE)


def regularize_cuts(rects, sizes, grid=5):
    """`rects` with every cut bigger than its layer's cut size (`sizes`: {via
    layer: (w, h)}) replaced by one cut of that size, centred and snapped
    down to `grid`. The router's crossover mirror merged two same-net vias
    30 nm apart into one 0.15 x 0.18 cut (strong_arm_latch's OUTP,
    via.1a_b); both pads were sized around the two, so the centred one stays
    enclosed. Cuts of the right size, and via arrays' cuts, pass as they are."""
    out = []
    for r in rects:
        layer, x0, y0, x1, y1 = r
        size = sizes.get(layer)
        if size and x1 - x0 >= size[0] and y1 - y0 >= size[1] and (x1 - x0, y1 - y0) != tuple(size):
            w, h = size
            nx0 = (x0 + x1 - w) // 2 // grid * grid
            ny0 = (y0 + y1 - h) // 2 // grid * grid
            r = (layer, nx0, ny0, nx0 + w, ny0 + h)
        out.append(r)
    return out


def drop_touching_cuts(rects, cut_layers):
    """`rects` ([(layer, x0, y0, x1, y1)], one net) without the cuts that touch
    or overlap an earlier, different cut on their layer: two such cuts merge
    into one non-rectangular cut (via.1a). Both sit in the net's own,
    overlapping metal, so the first carries the connection. Identical repeats
    stay (they merge into one legal cut)."""
    kept, out = {}, []
    for r in rects:
        layer, x0, y0, x1, y1 = r
        if layer in cut_layers:
            if any(k != (x0, y0, x1, y1) and x0 <= k[2] and k[0] <= x1 and y0 <= k[3] and k[1] <= y1
                   for k in kept.get(layer, [])):
                continue
            kept.setdefault(layer, []).append((x0, y0, x1, y1))
        out.append(r)
    return out


def paint_routed_def(layout, cell, def_path, net_name, draw_by_name, dbu, min_widths=None):
    """Insert the routed geometry for `net_name` from a DEF into `cell`.

    Each rect is put on the 5 nm manufacturing grid and grown to its layer's
    min width (`min_widths`: layer name -> width in layers.json units, as
    load_layers returns it) -- see legalize_rect."""
    scale = (1.0 / dbu) / layout.dbu
    grid = max(1, round(MFG_GRID_UM / layout.dbu))
    inserted, adjusted = 0, []
    rects = def_net_rects(def_path, net_name)
    cuts = {n for n in draw_by_name if n.startswith("V") and n[1:].isdigit()}
    rects = regularize_cuts(rects, cut_sizes())
    for layer_name, x0, y0, x1, y1 in drop_touching_cuts(rects, cuts):
        spec = draw_by_name.get(layer_name)
        if spec is None:
            continue
        idx = layout.layer(*spec)
        min_w = (min_widths or {}).get(layer_name, 0) * scale
        raw = (round(x0 * scale), round(y0 * scale), round(x1 * scale), round(y1 * scale))
        fixed = legalize_rect(x0 * scale, y0 * scale, x1 * scale, y1 * scale, min_w, grid)
        if fixed != raw:
            # a safety net, not the fix: the router should emit legal shapes
            # (off-grid ones came from its corridor walls, fixed at source);
            # say so, so a regression there doesn't hide behind this
            adjusted.append((layer_name,) + raw)
        cell.shapes(idx).insert(db.Box(*fixed)).set_property(ROUTE_NET_PROP, net_name)
        inserted += 1
    if adjusted:
        print(f"[paint_routed_def] {net_name}: router emitted {len(adjusted)} rect(s) off the "
              f"{grid}-dbu grid or under min width, adjusted: {adjusted[:3]}", file=sys.stderr)
    return inserted


def rip_up_net(layout, cell, net_name):
    """Delete every shape in `cell` (not its children) that the router painted
    for `net_name`; return how many. Device pins live in child cells and
    power-grid straps carry no ROUTE_NET_PROP, so neither is touched."""
    removed = 0
    for li in layout.layer_indexes():
        doomed = [s for s in cell.shapes(li).each()
                  if s.property(ROUTE_NET_PROP) == net_name]
        for s in doomed:
            cell.shapes(li).erase(s)
        removed += len(doomed)
    return removed


def tag_hand_wiring(layout, cell, layers_json):
    """Tag the untagged metal/via draw shapes of `cell` (top cell only) with
    the one net their conductor reaches: property 101 = net, 102 = "hand".

    Resolved like nets_of_selection: on the shape's own layer, from its own
    polygon, through one conductor index. Returns {"tagged": n, "shorts":
    [(layer, bbox_dbu, [nets])] (reaching 2+ nets: left untagged), "floating":
    n (reaching none: left alone)}."""
    metals, labels, vias, draw_by_name, _w = load_layers(layers_json)
    by_key = {spec: name for name, spec in draw_by_name.items()}
    cond = conductor_index(layout, cell, metals, vias)
    # labelled() keeps one text per root, which would hide a short that merged
    # two nets into one island: collect every text's roots separately.
    texts = {t for _l, lspec in _label_specs(labels) for (t, _x, _y) in all_label_hits(layout, cell, lspec)}
    nets_of_root = {}
    for t in texts:
        for r in cond.labelled(layout, cell, labels, t):
            nets_of_root.setdefault(r, set()).add(t)
    out = {"tagged": 0, "shorts": [], "floating": 0}
    for li in layout.layer_indexes():
        info = layout.get_info(li)
        lname = by_key.get((info.layer, info.datatype))
        if lname is None:
            continue
        todo = []
        for s in cell.shapes(li).each():
            if s.property(ROUTE_NET_PROP) is not None or not (s.is_box() or s.is_polygon() or s.is_path()):
                continue
            nets = sorted(set().union(*(nets_of_root.get(r, ())
                                        for r in cond.touching(lname, db.Region(s.polygon)))))
            if len(nets) == 1:
                todo.append((s, nets[0]))
            elif nets:
                out["shorts"].append((lname, s.bbox(), nets))
            else:
                out["floating"] += 1
        for s, net in todo:
            s.set_property(ROUTE_NET_PROP, net)
            s.set_property(PROP_ORIGIN, "hand")
        out["tagged"] += len(todo)
    return out


def net_debug_obstacles(lef_path):
    """{layer: [rects]} the router saw for a net, from its HANAN_DEBUG_NET dump."""
    if not os.path.exists(lef_path):
        return {}
    with open(lef_path, errors="ignore") as f:
        text = f.read()
    m = re.search(r"\n  OBS\n(.*?)\n  END\n", text, re.S)
    if not m:
        return {}
    out, layer = {}, None
    for line in m.group(1).splitlines():
        lm = re.match(r"\s*LAYER (\S+) ;", line)
        if lm:
            layer = lm.group(1)
            continue
        rm = re.match(r"\s*RECT (\S+) (\S+) (\S+) (\S+) ;", line)
        if rm and layer and layer != "BBOX":
            out.setdefault(layer, []).append(tuple(float(v) for v in rm.groups()))
    return out


OBSTACLE_DATATYPE = 98  # on each metal's own layer number


def paint_net_obstacles(layout, cell, lef_path, draw_by_name, dbu,
                         datatype=OBSTACLE_DATATYPE):
    """Paint net_debug_obstacles() onto debug layers."""
    inserted = 0
    for layer_name, rects in net_debug_obstacles(lef_path).items():
        spec = draw_by_name.get(layer_name)
        if spec is None:
            continue
        idx = layout.layer(spec[0], datatype)
        for x0, y0, x1, y1 in rects:
            box = db.Box(round(x0 / dbu), round(y0 / dbu),
                          round(x1 / dbu), round(y1 / dbu))
            cell.shapes(idx).insert(box)
            inserted += 1
    return inserted


def complete_net_on_layout(layout, cell, layers_json, net_name, router_bin,
                            work_dir, uu=1000, margin_um=5.0, rsmt=True,
                            show_corridor=True, show_obstacles=True,
                            corridor_layer_spec=None, corridor_margin_um=0.0,
                            waypoints_layer_spec=None, corridor_pitch=None,
                            corridor_guide_weight=None, layout_path=None, verbose=None):
    """Route and paint the missing connections of one net; return a result dict.
    The router's full log is kept under route_log_dir(layout_path) -- the
    layout's file, when it has one -- and named in the result's "log_path"."""
    metals, labels, vias, draw_by_name, widths = load_layers(layers_json)
    islands, all_by_layer = net_islands(layout, cell, metals, labels, vias, net_name)

    if not islands:
        return {"status": "not_found", "net": net_name}
    if len(islands) == 1:
        return {"status": "already_connected", "net": net_name}

    bbox = None
    for island in islands:
        for region in island.values():
            b = region.bbox()
            bbox = b if bbox is None else bbox + b
    corridor = (user_corridor_region(layout, cell, corridor_layer_spec)
                if corridor_layer_spec else db.Region())
    if not corridor.is_empty():
        if corridor_margin_um:
            # grow before it feeds the work-area bbox so the corridor stays inside
            corridor = corridor.sized(round(corridor_margin_um / layout.dbu))
        # the work area must cover the corridor, not just the islands
        bbox = bbox + corridor.bbox()

    waypoints = (nearest_waypoint_path(layout, cell, islands, waypoints_layer_spec)
                 if waypoints_layer_spec else [])
    if waypoints:
        # the work area must cover the clicked path, or detours get clipped
        wxs = [p[0] for p in waypoints]
        wys = [p[1] for p in waypoints]
        bbox = bbox + db.Box(min(wxs), min(wys), max(wxs), max(wys))

    margin = round(margin_um / layout.dbu)
    die_box = bbox.enlarged(margin, margin)
    work_area = db.Region(die_box)

    target_shapes = db.Region()
    for island in islands:
        for region in island.values():
            target_shapes += region
    keepout = device_keepout(layout, cell)
    obstacles_by_layer = {lname: ((region + keepout) & work_area) - target_shapes
                           for lname, region in all_by_layer.items()}
    obstacles_by_layer.update(via_obstacles(layout, cell, vias, work_area))

    if not corridor.is_empty():
        # pad each pin island so the escape-point search has a legal direction
        pin_clearance = max(round(1.0 / layout.dbu), 1)
        allowed = corridor + target_shapes.sized(pin_clearance)
        # solid confinement: everything outside the corridor is an obstacle
        outside = work_area - allowed
        for lname in metals:
            obstacles_by_layer[lname] = obstacles_by_layer.get(lname, db.Region()) + outside

    dbu_um = layout.dbu  # native layout units are already microns/dbu
    bbox_um = (die_box.left * dbu_um, die_box.bottom * dbu_um,
               die_box.right * dbu_um, die_box.top * dbu_um)

    virtual_pins_um = None
    if not corridor.is_empty():
        # virtual pins along the corridor give the Hanan grid coordinates inside it
        pin_layer = min(widths, key=widths.get, default=None) if widths else None
        pin_layer = pin_layer if pin_layer in metals else next(iter(metals), None)
        if pin_layer:
            rects_um = []
            pieces = corridor.decompose_trapezoids_to_region()
            for p in pieces.each():
                b = p.bbox()
                w, h = b.width(), b.height()
                if min(w, h) < pin_clearance:
                    continue  # sliver too small to safely hold a pin
                size = max(1, min(w, h, pin_clearance * 4))
                cx, cy = b.center().x, b.center().y
                vp = db.Box(cx - size // 2, cy - size // 2, cx - size // 2 + size, cy - size // 2 + size)
                rects_um.append((vp.left * dbu_um, vp.bottom * dbu_um, vp.right * dbu_um, vp.top * dbu_um))
            if rects_um:
                virtual_pins_um = {pin_layer: rects_um}

    corridor_topology_um = ([(x * dbu_um, y * dbu_um) for x, y in waypoints]
                             if waypoints else None)

    placement_path, ndr_path, lef_path = build_router_inputs(
        work_dir, net_name, islands, obstacles_by_layer, dbu_um, uu, bbox_um,
        widths, virtual_pins_um, corridor_topology_um, corridor_pitch,
        corridor_guide_weight)
    run = run_router(
        router_bin, layers_json, placement_path, lef_path, ndr_path,
        work_dir, uu, net_name, rsmt, verbose=verbose,
        log_dir=route_log_dir(layout_path), log_tag=f"{cell.name}-{net_name}")
    rc, log, routed_def, debug_lef = run
    if rc != 0 or not os.path.exists(routed_def):
        return {"status": "route_failed", "net": net_name, "log": log, "log_path": run.log_path}

    inserted = paint_routed_def(layout, cell, routed_def, net_name, draw_by_name, uu,
                                min_widths=widths)
    hier_lef = os.path.join(work_dir, "route_out", "TOP_CONC_0_interim_hier.lef")
    corridor_shapes = (paint_rsmt_corridor(layout, cell, routed_def, net_name, uu)
                        if rsmt and show_corridor else 0)
    corridor_wall_shapes = (paint_corridor_walls(layout, cell, hier_lef, net_name, dbu_um)
                             if rsmt and show_corridor else 0)
    obstacle_shapes = (paint_net_obstacles(layout, cell, debug_lef, draw_by_name, dbu_um)
                        if show_obstacles else 0)
    islands2, now_by_layer = net_islands(layout, cell, metals, labels, vias, net_name)
    holes_filled = (close_net_gaps(layout, cell, metals, labels, vias, net_name, islands2[0],
                                   draw_by_name, now_by_layer, widths, uu, load_min_areas(layers_json))
                    if len(islands2) == 1 else 0)
    return {"status": "completed" if len(islands2) == 1 else "still_broken",
            "holes_filled": holes_filled,
            "net": net_name, "islands_before": len(islands),
            "islands_after": len(islands2), "shapes_inserted": inserted,
            "corridor_shapes": corridor_shapes,
            "corridor_wall_shapes": corridor_wall_shapes,
            "obstacle_shapes": obstacle_shapes,
            "layout": layout, "log": log, "log_path": run.log_path}


def complete_net_from_points(layout, cell, layers_json, points, router_bin,
                              work_dir, uu=1000, margin_um=5.0, rsmt=True,
                              show_corridor=True, show_obstacles=True,
                              waypoints_layer_spec=WAYPOINT_LAYER,
                              corridor_pitch=None, corridor_guide_weight=None,
                              layout_path=None, verbose=None):
    """complete_net_on_layout for the net under the given world points."""
    metals, labels, vias, _draw, _widths = load_layers(layers_json)
    if not points:
        return {"status": "no_selection",
                "note": "select at least one shape on the broken net first"}

    names, unresolved = set(), 0
    for (x, y) in points:
        n = net_name_for_point(layout, cell, metals, labels, vias, x, y)
        if n is None:
            unresolved += 1
        else:
            names.add(n)

    if not names:
        return {"status": "no_net_found",
                "note": "none of the selected shapes reach a net-name label"}
    if len(names) > 1:
        return {"status": "ambiguous_selection", "nets": sorted(names),
                "note": "selection spans more than one net"}

    net_name = next(iter(names))
    result = complete_net_on_layout(layout, cell, layers_json, net_name,
                                     router_bin, work_dir, uu, margin_um, rsmt,
                                     show_corridor, show_obstacles,
                                     waypoints_layer_spec=waypoints_layer_spec,
                                     corridor_pitch=corridor_pitch,
                                     corridor_guide_weight=corridor_guide_weight,
                                     layout_path=layout_path, verbose=verbose)
    result["resolved_from_selection"] = True
    if unresolved:
        result["unresolved_points"] = unresolved
    return result


def trace_nets(layout, cell, layers_json):
    """{net: {"fragments": n, "polygons": [(layer_index, Polygon), ...]}} for every labelled net.

    Runs KLayout's own NetTracer (db.NetTracer, the engine behind Tools > Trace Net) with a connectivity
    built from layers.json's via stacks, seeded at each of the net's labels on that label's metal, through
    the whole hierarchy; polygons come back in `cell` coordinates. A label whose point another seed of the
    same net already reached adds nothing; every other seed is one more fragment."""
    metals, labels, vias, _draw, _widths = load_layers(layers_json)
    spec = lambda s: f"{s[0]}/{s[1]}"
    tech = db.NetTracerConnectivity()
    for _vname, gno, dt, a, b in vias:
        if a in metals and b in metals:
            tech.connection(spec(metals[a]), spec((gno, dt)), spec(metals[b]))
    order = list(reversed(list(metals)))                  # top metal first, as _Conductors.at does
    nets = {}
    for lname, lspec in _label_specs(labels):
        for (text, x, y) in all_label_hits(layout, cell, lspec):
            net = nets.setdefault(text, {"fragments": 0, "polygons": []})
            probe = db.Region(db.Box(x - EPS, y - EPS, x + EPS, y + EPS))
            # only the label's own metal: same-net metal of another layer merely
            # overlapping the label (no via) is a different fragment
            own = layout.find_layer(*metals[lname]) if lname in metals else None
            if any(li == own and not probe.interacting(db.Region(p)).is_empty()
                   for li, p in net["polygons"]):
                continue
            for mname in ([lname] if lname in metals else []) + order:
                li = layout.find_layer(*metals[mname])
                if li is None:
                    continue
                tracer = db.NetTracer()
                tracer.trace(tech, layout, cell, db.Point(x, y), li)
                if tracer.num_elements():
                    net["fragments"] += 1
                    for e in tracer.each_element():
                        net["polygons"].append((e.layer(), e.trans() * e.shape().polygon))
                    break
    return nets


def all_net_names(layout, cell, labels):
    """Every net label text in the hierarchy."""
    names = set()
    for lname, lspec in _label_specs(labels):
        for (text, x, y) in all_label_hits(layout, cell, lspec):
            names.add(text)
    return sorted(names)


def symmetric_nets_from_placement(placement_json):
    """[(net1, net2), ...] the xschem flow matched as mirror-symmetric
    (bench/circuits/net_symmetry.py) and wrote to its .sfp_pcells.json; [] if
    there is no such file or it lists none."""
    if not placement_json or not os.path.isfile(placement_json):
        return []
    try:
        with open(placement_json) as f:
            return [tuple(p[:2]) for p in json.load(f).get("symmetric_nets", [])]
    except (OSError, ValueError):
        return []


def placement_lvs_netlist(placement_json, top=None):
    """The netlist the xschem flow's placement must match in LVS: its
    "lvs_netlist" (the schematic netlist plus the dummies finger arrays and
    interleaved cells carry), else <top>.lvs.sp beside the placement JSON;
    None if neither exists, or if the placement is of another `top` (one
    KLayout serves every xschem save). xschem's own netlist lacks those
    dummies (the user's LDO failed LVS on one floating dummy PMOS given
    ldo.spice), and an old one has old sizes (the user's latch: W 1 vs 10)."""
    if not placement_json or not os.path.isfile(placement_json):
        return None
    try:
        with open(placement_json) as f:
            data = json.load(f)
    except (OSError, ValueError):
        return None
    if top is not None and data.get("top") not in (None, top):
        return None
    cand = [data.get("lvs_netlist")]
    if data.get("top"):
        cand.append(os.path.join(os.path.dirname(placement_json), f"{data['top']}.lvs.sp"))
    return next((c for c in cand if c and os.path.isfile(c)), None)


def lvs_failure_lines(comp_out_text, limit=12):
    """The comp.out lines saying why LVS failed (mismatch counts, property
    errors with their values, pin trouble); [] when it matched."""
    if lvs_matched(comp_out_text):
        return []
    keys = ("mismatch", "property errors", "circuit1:", "no matching", "final result", "do not match")
    return [l for l in comp_out_text.splitlines() if any(k in l.lower() for k in keys)][:limit]


def lvs_matched(comp_out_text):
    """True if a netgen comp.out says the circuits match uniquely AND lists
    no property errors -- netgen prints "Circuits match uniquely." even when
    every W differs (the user's latch against a stale netlist: W 1 vs 10)."""
    lines = comp_out_text.splitlines()
    return (any("Final result: Circuits match uniquely." in l for l in lines)
            and not any("property errors" in l.lower() for l in lines))


def self_symmetric_nets_from_placement(placement_json):
    """[(net, "V"|"H", axis um or None), ...]: the nets the xschem flow found
    mirroring onto themselves ([net, axis, position nm] in its
    .sfp_pcells.json); [] if there is no such file or it lists none."""
    if not placement_json or not os.path.isfile(placement_json):
        return []
    try:
        with open(placement_json) as f:
            entries = json.load(f).get("self_symmetric_nets", [])
    except (OSError, ValueError):
        return []
    return [(e[0], e[1], e[2] / 1000.0 if len(e) > 2 and e[2] is not None else None)
            for e in entries if len(e) >= 2]


def complete_nets_on_layout(layout, cell, layers_json, net_names, router_bin,
                             work_dir, uu=1000, margin_um=5.0, rsmt=True,
                             show_corridor=True,
                             waypoints_layer_spec=WAYPOINT_LAYER,
                             corridor_pitch=None, corridor_guide_weight=None,
                             symmetric_nets=None, self_symmetric_nets=None,
                             layout_path=None, verbose=None):
    """Route several nets in one router pass, each optionally along its own
    drawn corridor. `symmetric_nets` ([(net1, net2), ...]): pairs routed as
    mirror images when both are in this pass; `self_symmetric_nets` ([(net,
    "V"|"H", axis um or None), ...]): nets routed as their own mirror image.
    The router's full log is kept under route_log_dir(layout_path) -- the
    layout's file, when it has one -- and named in results["log_path"]."""
    metals, labels, vias, draw_by_name, widths = load_layers(layers_json)

    results = {}
    per_net_islands = {}
    all_by_layer = None
    for net_name in net_names:
        islands, layer_metal = net_islands(layout, cell, metals, labels, vias, net_name)
        all_by_layer = all_by_layer or layer_metal
        if not islands:
            results[net_name] = {"status": "not_found", "net": net_name}
        elif len(islands) == 1:
            results[net_name] = {"status": "already_connected", "net": net_name}
        else:
            per_net_islands[net_name] = islands

    if not per_net_islands:
        return results

    bbox = None
    for islands in per_net_islands.values():
        for island in islands:
            for region in island.values():
                b = region.bbox()
                bbox = b if bbox is None else bbox + b

    def island_centers(islands):
        centers = []
        for island in islands:
            for region in island.values():
                b = region.bbox()
                centers.append(((b.left + b.right) / 2, (b.bottom + b.top) / 2))
        return centers

    def nearest_dist(centers, path):
        best = None
        for (px, py) in path:
            for (cx, cy) in centers:
                d = abs(px - cx) + abs(py - cy)
                if best is None or d < best:
                    best = d
        return best if best is not None else float("inf")

    dbu_um = layout.dbu
    net_corridor_topology_um = {}
    paths = read_all_waypoint_paths(layout, cell, waypoints_layer_spec) if waypoints_layer_spec else []
    if paths:
        # greedy nearest-first assignment, one path per net at most -- two
        # nets wanting the same drawn corridor need two copies of it.
        candidates = []
        for net_name, islands in per_net_islands.items():
            centers = island_centers(islands)
            for pi, path in enumerate(paths):
                candidates.append((nearest_dist(centers, path), net_name, pi))
        candidates.sort(key=lambda t: t[0])
        assigned_nets, used_paths = set(), set()
        for dist, net_name, pi in candidates:
            if net_name in assigned_nets or pi in used_paths:
                continue
            assigned_nets.add(net_name)
            used_paths.add(pi)
            net_corridor_topology_um[net_name] = [(x * dbu_um, y * dbu_um) for x, y in paths[pi]]
        for pi in used_paths:
            xs = [p[0] for p in paths[pi]]
            ys = [p[1] for p in paths[pi]]
            bbox = bbox + db.Box(min(xs), min(ys), max(xs), max(ys))

    margin = round(margin_um / layout.dbu)
    die_box = bbox.enlarged(margin, margin)
    work_area = db.Region(die_box)

    target_shapes = db.Region()
    for islands in per_net_islands.values():
        for island in islands:
            for region in island.values():
                target_shapes += region
    keepout = device_keepout(layout, cell)
    obstacles_by_layer = {lname: ((region + keepout) & work_area) - target_shapes
                           for lname, region in all_by_layer.items()}
    obstacles_by_layer.update(via_obstacles(layout, cell, vias, work_area))

    bbox_um = (die_box.left * dbu_um, die_box.bottom * dbu_um,
               die_box.right * dbu_um, die_box.top * dbu_um)
    nets_for_router = [(net_name, islands, net_corridor_topology_um.get(net_name))
                        for net_name, islands in per_net_islands.items()]
    placement_path, ndr_path, lef_path = build_router_inputs_multi(
        work_dir, nets_for_router, obstacles_by_layer, dbu_um, uu, bbox_um,
        widths, corridor_pitch, corridor_guide_weight,
        symmetric_nets=[tuple(p[:2]) for p in (symmetric_nets or ())],
        self_symmetric_nets=self_symmetric_nets)

    # HANAN_DEBUG_NET=1 dumps a debug LEF for every net
    run = run_router(
        router_bin, layers_json, placement_path, lef_path, ndr_path,
        work_dir, uu, "1", rsmt, verbose=verbose,
        log_dir=route_log_dir(layout_path), log_tag=cell.name)
    rc, log, routed_def, _debug_lef = run
    results["log_path"] = run.log_path
    if rc != 0 or not os.path.exists(routed_def):
        for net_name in per_net_islands:
            results[net_name] = {"status": "route_failed", "net": net_name, "log": log,
                                 "log_path": run.log_path}
        return results

    for net_name, islands in per_net_islands.items():
        inserted = paint_routed_def(layout, cell, routed_def, net_name, draw_by_name, uu,
                                min_widths=widths)
        corridor_shapes = (paint_rsmt_corridor(layout, cell, routed_def, net_name, uu)
                            if rsmt and show_corridor else 0)
        islands2, now_by_layer = net_islands(layout, cell, metals, labels, vias, net_name)
        holes_filled = (close_net_gaps(layout, cell, metals, labels, vias, net_name, islands2[0],
                                       draw_by_name, now_by_layer, widths, uu, load_min_areas(layers_json))
                        if len(islands2) == 1 else 0)
        results[net_name] = {
            "status": "completed" if len(islands2) == 1 else "still_broken",
            "holes_filled": holes_filled,
            "net": net_name, "islands_before": len(islands),
            "islands_after": len(islands2), "shapes_inserted": inserted,
            "corridor_shapes": corridor_shapes,
            "had_corridor": net_name in net_corridor_topology_um,
        }
    results["layout"] = layout
    results["log"] = log
    return results


def complete_net(gds_path, layers_json, net_name, router_bin, work_dir,
                  top_cell=None, uu=1000, margin_um=5.0, rsmt=True,
                  show_corridor=True, show_obstacles=True):
    """File-based wrapper around `complete_net_on_layout` for CLI/test use --
    reads `gds_path` fresh and returns the (modified, in-memory) layout for
    the caller to write out; never touches the file on disk itself."""
    layout = db.Layout()
    layout.read(gds_path)
    cell = layout.top_cell() if top_cell is None else layout.cell(top_cell)
    return complete_net_on_layout(layout, cell, layers_json, net_name,
                                   router_bin, work_dir, uu, margin_um, rsmt,
                                   show_corridor, show_obstacles, layout_path=gds_path)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("-g", "--gds", required=True)
    ap.add_argument("-l", "--layers", required=True)
    ap.add_argument("-n", "--net", required=True)
    ap.add_argument("-o", "--out", required=True, help="GDS to write the result to")
    ap.add_argument("--router", default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)), "..", "hanan_router"))
    ap.add_argument("--top-cell", default=None)
    ap.add_argument("--uu", type=int, default=1000)
    ap.add_argument("--margin", type=float, default=5.0)
    ap.add_argument("--no-rsmt", action="store_true",
                     help="don't confine routing to an RSMT corridor (on by default)")
    ap.add_argument("--no-corridor", action="store_true",
                     help=f"don't paint the RSMT corridor onto layer {CORRIDOR_LAYER} (on by default)")
    ap.add_argument("--no-obstacles", action="store_true",
                     help="don't paint the obstacles the router actually saw for this net, onto "
                          f"each obstacle metal's own layer at datatype {OBSTACLE_DATATYPE} (on by default)")
    a = ap.parse_args()

    # the router's live log lines go to stderr: stdout stays the JSON result
    with tempfile.TemporaryDirectory() as work_dir, contextlib.redirect_stdout(sys.stderr):
        result = complete_net(a.gds, a.layers, a.net, a.router, work_dir,
                               top_cell=a.top_cell, uu=a.uu, margin_um=a.margin,
                               rsmt=not a.no_rsmt, show_corridor=not a.no_corridor,
                               show_obstacles=not a.no_obstacles)
    layout = result.pop("layout", None)
    print(json.dumps(result, indent=2, default=str))
    if layout is not None:
        layout.write(a.out)
        print(f"wrote {a.out}")
    sys.exit(0 if result["status"] == "completed" else 1)


if __name__ == "__main__":
    main()
