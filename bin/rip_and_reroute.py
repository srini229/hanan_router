#!/usr/bin/env python3
"""Generalized version of the ota2 vdd/vss experiment: given any real,
hierarchical sky130 GDS, find its top cell's direct sub-block references
(instances that themselves have further sub-hierarchy -- the actual
devices/generator primitives, treated as fixed macros with real pins),
identify top-level net labels that genuinely touch 2+ of those blocks (or
a chip-boundary rail), delete every top-level-owned wire/via between them,
and re-route with hanan_router using NDR widths measured directly from the
manual layout's own trunk traces. Reports wirelength: manual (measured
Steiner/HPWL proxy) vs router (actual, with matched widths).

This is deliberately the SAME methodology validated on ota2's
bg__se_folded_cascode_p (vdd/vss), generalized and parameterized instead
of re-derived per design.
"""
import argparse
import json
import math
import os
import re
import sys
from collections import Counter, defaultdict

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gdstk
import klayout.db as db
import klayout_autocomplete as ka
import check_nets as cn
from lyt_layers import lyt_layer_map
from shapely.geometry import Point
from shapely.strtree import STRtree

LYT = "/cad/share/pdk/sky130A/libs.tech/klayout/tech/sky130A.lyt"
HERE = os.path.dirname(os.path.abspath(__file__))
UU = 1000
METAL_LAYERS = ("li1", "M1", "M2", "M3", "M4", "M5")


def default_router():
    """The router built in the checkout this script is in."""
    return os.path.join(os.path.dirname(HERE), "hanan_router")


def default_layers(env=os.environ):
    """The router's layer file: $HANAN_LAYERS_JSON, else the one in the
    sky130-benchmarks tree at $SKY130_BENCH, else None."""
    if env.get("HANAN_LAYERS_JSON"):
        return env["HANAN_LAYERS_JSON"]
    if env.get("SKY130_BENCH"):
        return os.path.join(env["SKY130_BENCH"], "bench", "primitives", "lib", "sky130.layers.json")
    return None


def find_top_cell(lib):
    cells = {c.name: c for c in lib.cells}
    referenced = set()
    for c in lib.cells:
        for r in c.references:
            referenced.add(r.cell.name)
    tops = [n for n in cells if n not in referenced and not n.startswith("$$$")]
    if len(tops) != 1:
        raise ValueError(f"expected exactly one top cell, found {tops}")
    return cells[tops[0]]


def run(gds_path, out_dir, min_block_shapes=20, edge_tol_um=0.05, label_search_um=3.0,
        block_pad_um=0.3, verbose=True, layers=None, router=None):
    layers = layers or default_layers()
    router = router or default_router()
    if not layers:
        sys.exit("no layer file: pass --layers, or set $HANAN_LAYERS_JSON to the router's sky130 layers.json")
    os.makedirs(out_dir, exist_ok=True)
    draw, via = lyt_layer_map(LYT)
    glib = gdstk.read_gds(gds_path)
    gtop = find_top_cell(glib)
    dbu_scale = glib.unit / 1e-6
    top_name = gtop.name
    if verbose:
        print(f"gds={gds_path} top={top_name} bbox={gtop.bounding_box()}")

    BLOCKS = sorted({r.cell.name for r in gtop.references if r.cell.references})
    block_world_bbox, block_local_bbox, block_origin = {}, {}, {}
    for ref in gtop.references:
        if ref.cell.name in BLOCKS and ref.cell.name not in block_world_bbox:
            (x0, y0), (x1, y1) = ref.cell.bounding_box()
            ox, oy = ref.origin[0]*dbu_scale, ref.origin[1]*dbu_scale
            block_world_bbox[ref.cell.name] = (ox+x0, oy+y0, ox+x1, oy+y1)
            block_local_bbox[ref.cell.name] = (x0, y0, x1, y1)
            block_origin[ref.cell.name] = (ox, oy)
    if verbose:
        print(f"{len(BLOCKS)} block type(s): {BLOCKS}")

    def which_block(bounds):
        cx, cy = (bounds[0]+bounds[2])/2, (bounds[1]+bounds[3])/2
        for name, (bx0, by0, bx1, by1) in block_world_bbox.items():
            if bx0-block_pad_um <= cx <= bx1+block_pad_um and by0-block_pad_um <= cy <= by1+block_pad_um:
                return name
        return None

    shapes, tags, find = cn.trace(gds_path, top_name, "", layer_source=(draw, via))
    tree = STRtree(shapes)
    (cx0, cy0), (cx1, cy1) = gtop.bounding_box()
    CHIP = (cx0*dbu_scale, cy0*dbu_scale, cx1*dbu_scale, cy1*dbu_scale)

    nets = {}
    seen = set()
    for lbl in gtop.labels:
        if lbl.text in seen:
            continue
        seen.add(lbl.text)
        x, y = lbl.origin[0]*dbu_scale, lbl.origin[1]*dbu_scale
        idxs = list(tree.query(Point(x, y).buffer(label_search_um)))
        if not idxs:
            continue
        best = min(idxs, key=lambda i: shapes[i].distance(Point(x, y)))
        root = find(best)
        members = [i for i in range(len(shapes)) if find(i) == root]
        by_block, fabric = {}, []
        for i in members:
            blk = which_block(shapes[i].bounds)
            (by_block.setdefault(blk, []) if blk else fabric).append(i) if blk else fabric.append(i)
        boundary = False
        for i in fabric:
            b = shapes[i].bounds
            if (b[0] <= CHIP[0]+edge_tol_um or b[2] >= CHIP[2]-edge_tol_um or
                    b[1] <= CHIP[1]+edge_tol_um or b[3] >= CHIP[3]-edge_tol_um):
                boundary = True
                break
        nets[lbl.text] = {"members": members, "by_block": by_block, "fabric": fabric, "boundary": boundary}

    # keep only genuine top-level nets: touch >=2 blocks, or >=1 block + boundary
    route_nets = {}
    for n, d in nets.items():
        n_terms = len(d["by_block"]) + (1 if d["boundary"] else 0)
        if n_terms >= 2:
            route_nets[n] = d
    if verbose:
        print(f"{len(nets)} labeled net(s), {len(route_nets)} genuinely multi-terminal top-level net(s):")
        for n, d in route_nets.items():
            print(f"  {n}: blocks={list(d['by_block'])} boundary={d['boundary']} fabric={len(d['fabric'])}")

    if not route_nets:
        return {"gds": gds_path, "top": top_name, "status": "no_routable_top_level_nets",
                "n_labels": len(nets)}

    def dominant_metal_layer(idxs):
        metal_idxs = [i for i in idxs if tags[i] in METAL_LAYERS]
        use = metal_idxs if metal_idxs else idxs
        layer_count = Counter(tags[i] for i in use)
        dom_layer = layer_count.most_common(1)[0][0]
        dom_idxs = [i for i in use if tags[i] == dom_layer]
        b = [shapes[i].bounds for i in dom_idxs]
        bbox = (min(x[0] for x in b), min(x[1] for x in b), max(x[2] for x in b), max(x[3] for x in b))
        return dom_layer, bbox

    def boundary_terminal(fab_idxs):
        best = None
        for i in fab_idxs:
            if tags[i] not in METAL_LAYERS:
                continue
            b = shapes[i].bounds
            for edge, dist in [("L", b[0]-CHIP[0]), ("R", CHIP[2]-b[2]), ("B", b[1]-CHIP[1]), ("T", CHIP[3]-b[3])]:
                if dist <= 0.5 and (best is None or dist < best[0]):
                    best = (dist, edge, i)
        if best is None:
            return None
        _, edge, i = best
        return edge, tags[i], shapes[i].bounds

    def clip3(bbox, edge=None):
        x0, y0, x1, y1 = bbox
        if x1-x0 > 3:
            if edge == "L": x1 = x0+3
            elif edge == "R": x0 = x1-3
            else: x1 = x0+3
        if y1-y0 > 3:
            if edge == "B": y1 = y0+3
            elif edge == "T": y0 = y1-3
            else: y1 = y0+3
        return (x0, y0, x1, y1)

    terminals = {}
    for n, d in route_nets.items():
        ts = []
        for blk, idxs in d["by_block"].items():
            layer, bbox = dominant_metal_layer(idxs)
            ts.append(("block", blk, layer, clip3(bbox)))
        if d["boundary"]:
            bt = boundary_terminal(d["fabric"])
            if bt:
                edge, layer, bbox = bt
                ts.append(("boundary", None, layer, clip3(bbox, edge)))
        if len(ts) >= 2:
            terminals[n] = ts
    route_nets = {n: d for n, d in route_nets.items() if n in terminals}

    # manual widths per (net, layer): real long trunk traces only (aspect ratio
    # filter excludes via-pad-ish square shapes)
    manual_widths = {}
    for n, d in route_nets.items():
        wbl = defaultdict(list)
        for i in d["fabric"]:
            lname = tags[i]
            if lname not in METAL_LAYERS:
                continue
            x0, y0, x1, y1 = shapes[i].bounds
            dx, dy = x1-x0, y1-y0
            lo, hi = min(dx, dy), max(dx, dy)
            if hi < 3 or (hi/lo if lo > 0 else 0) < 3:
                continue
            wbl[lname].append(lo)
        manual_widths[n] = {lname: round(max(ws), 4) for lname, ws in wbl.items()}
    if verbose:
        print("manual trunk widths (um):", manual_widths)

    # --- build combined placement + LEF ---
    rebased_origin, rebased_size = {}, {}
    for blk in BLOCKS:
        x0, y0, x1, y1 = block_local_bbox[blk]
        ox, oy = block_origin[blk]
        rebased_origin[blk] = (ox+x0, oy+y0)
        rebased_size[blk] = (x1-x0, y1-y0)

    def to_local(blk, world_bbox):
        ox, oy = rebased_origin[blk]
        x0, y0, x1, y1 = world_bbox
        return (x0-ox, y0-oy, x1-ox, y1-oy)

    leaves, instances = [], []
    inst_i = 0
    layer_of = {}
    for blk in BLOCKS:
        w, h = rebased_size[blk]
        term_list = []
        for n, ts in terminals.items():
            for kind, tblk, layer, wbbox in ts:
                if kind == "block" and tblk == blk:
                    term_list.append((n, layer, to_local(blk, wbbox)))
        leaf = {"abstract_name": blk, "concrete_name": blk,
                "bbox": [0, 0, round(w*UU), round(h*UU)],
                "terminals": [{"name": f"P_{n}", "rect": [round(v*UU) for v in lb]}
                              for n, layer, lb in term_list]}
        leaves.append(leaf)
        for n, layer, lb in term_list:
            layer_of[(blk, f"P_{n}")] = layer
        ox, oy = rebased_origin[blk]
        instances.append({"abstract_template_name": blk, "concrete_template_name": blk,
                           "fa_map": [{"actual": n, "formal": f"P_{n}"} for n, layer, lb in term_list],
                           "instance_name": f"I_{inst_i}",
                           "transformation": {"oX": round(ox*UU), "oY": round(oy*UU), "sX": 1, "sY": 1}})
        inst_i += 1

    BOUND_MARGIN = 1.0
    boundary_meta = {}
    for n, ts in terminals.items():
        for kind, blk, layer, wbbox in ts:
            if kind != "boundary":
                continue
            x0, y0, x1, y1 = wbbox
            w, h = x1-x0, y1-y0
            mw, mh = w+2*BOUND_MARGIN, h+2*BOUND_MARGIN
            macro = f"BOUND_{n}"
            leaves.append({"abstract_name": macro, "concrete_name": macro,
                            "bbox": [0, 0, round(mw*UU), round(mh*UU)],
                            "terminals": [{"name": "P", "rect": [round(BOUND_MARGIN*UU), round(BOUND_MARGIN*UU),
                                                                   round((BOUND_MARGIN+w)*UU), round((BOUND_MARGIN+h)*UU)]}]})
            layer_of[(macro, "P")] = layer
            instances.append({"abstract_template_name": macro, "concrete_template_name": macro,
                               "fa_map": [{"actual": n, "formal": "P"}], "instance_name": f"I_{inst_i}",
                               "transformation": {"oX": round((x0-BOUND_MARGIN)*UU), "oY": round((y0-BOUND_MARGIN)*UU), "sX": 1, "sY": 1}})
            boundary_meta[n] = (layer, wbbox)
            inst_i += 1

    placement = {"global_signals": [], "leaves": leaves,
                 "modules": [{"abstract_name": "TOP", "concrete_name": "TOP_CONC_0",
                              "bbox": [round(v*UU) for v in CHIP], "instances": instances, "parameters": []}]}

    def write_lef(path):
        with open(path, "w") as f:
            for leaf in leaves:
                lx0, ly0, lx1, ly1 = leaf["bbox"]
                f.write(f"MACRO {leaf['concrete_name']}\n  CLASS BLOCK ;\n  ORIGIN 0 0 ;\n")
                f.write(f"  UNITS\n    DATABASE MICRONS UNITS {UU} ;\n  END UNITS\n")
                f.write(f"  SIZE {lx1-lx0} BY {ly1-ly0} ;\n")
                for t in leaf["terminals"]:
                    tx0, ty0, tx1, ty1 = t["rect"]
                    lname = layer_of[(leaf["concrete_name"], t["name"])]
                    f.write(f"  PIN {t['name']}\n    DIRECTION INOUT ;\n    PORT\n")
                    f.write(f"      LAYER {lname} ;\n")
                    f.write(f"        RECT {tx0} {ty0} {tx1} {ty1} ;\n    END\n  END {t['name']}\n")
                f.write(f"END {leaf['concrete_name']}\n\n")

    placement_path = f"{out_dir}/placement.json"
    lef_path = f"{out_dir}/design.lef"
    ndr_path = f"{out_dir}/ndr.json"
    json.dump(placement, open(placement_path, "w"), indent=2)
    write_lef(lef_path)
    ndr = [{"module": "TOP_CONC_0", "obstacles": [],
            "nets": [{"name": n, "widths": manual_widths[n]} for n in route_nets if manual_widths.get(n)]}]
    json.dump(ndr, open(ndr_path, "w"), indent=2)

    route_out = f"{out_dir}/route_out"
    os.makedirs(route_out, exist_ok=True)
    import subprocess
    cmd = [router, "-d", layers, "-p", placement_path, "-l", lef_path, "-uu", str(UU),
           "-ndr", ndr_path, "-o", route_out, "-rsmt"]
    p = subprocess.run(cmd, capture_output=True, text=True, cwd=out_dir)
    log_path = f"{out_dir}/route.log"
    log_text = open(log_path, errors="ignore").read() if os.path.exists(log_path) else (p.stdout+p.stderr)

    result_nets = {}
    for m in re.finditer(r"WIRELENGTH NET TOP_CONC_0 (\S+) : (\d+) mst=(\d+) rsmt=(\d+) ratio=([\d.]+)", log_text):
        name, wl, mst, rsmt_, ratio = m.groups()
        result_nets[name] = {"router_wl_um": int(wl)/UU, "mst_um": int(mst)/UU, "rsmt_um": int(rsmt_)/UU, "ratio": float(ratio)}
    unrouted_m = re.search(r"ROUTE_SUMMARY module=TOP_CONC_0 nets=(\d+) unrouted=(\d+)", log_text)
    n_unrouted = int(unrouted_m.group(2)) if unrouted_m else None

    # manual wirelength proxy: HPWL over all terminal anchor centers for each net
    manual_wl = {}
    for n, ts in terminals.items():
        xs, ys = [], []
        for kind, blk, layer, wbbox in ts:
            x0, y0, x1, y1 = wbbox
            xs += [ (x0+x1)/2 ]; ys += [ (y0+y1)/2 ]
        manual_wl[n] = (max(xs)-min(xs)) + (max(ys)-min(ys))

    report = {"gds": gds_path, "top": top_name, "status": "ok",
              "n_labels": len(nets), "n_blocks": len(BLOCKS), "n_route_nets": len(route_nets),
              "n_unrouted": n_unrouted, "manual_widths": manual_widths,
              "nets": {n: {"n_terminals": len(terminals[n]),
                            "manual_hpwl_um": round(manual_wl.get(n, 0), 3),
                            **result_nets.get(n, {"router_wl_um": None})}
                       for n in route_nets}}
    json.dump(report, open(f"{out_dir}/report.json", "w"), indent=2)
    if verbose:
        print(json.dumps(report, indent=2))
    return report


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("gds")
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--layers", help="the router's layer file (default: $HANAN_LAYERS_JSON, else the one "
                                     "in the sky130-benchmarks tree at $SKY130_BENCH)")
    ap.add_argument("--router", help="router binary (default: this checkout's ./hanan_router)")
    a = ap.parse_args()
    run(a.gds, a.out, layers=a.layers, router=a.router)
