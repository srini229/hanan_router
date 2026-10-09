"""The router's right-click net actions -- Route and Delete routing -- free
of the GUI so they are tested headlessly (test/test_klayout_net_actions.py).
The KLayout macros (klayout/pymacros/hanan_net_context_menu.lym for the
canvas, hanan_net_panel.lym for the Nets panel) only turn a selection into
these calls; gui_run is their one entry point.

A selected shape names its net by its route tag (GDS property
ka.ROUTE_NET_PROP) when it has one -- so a routed segment cut off from every
label still resolves -- and otherwise by the net label its connected metal
reaches."""
import tempfile

import klayout.db as db

import klayout_autocomplete as ka

_SHAPE_KINDS = ("is_box", "is_polygon", "is_path", "is_text")


def picks_from_view(view, cv_index):
    """[(shape, transformation into the top cell)] for the shapes selected in
    `view`'s cellview `cv_index`. Instances and other cellviews are skipped."""
    picks = []
    for obj in view.each_object_selected():
        if obj.is_cell_inst() or obj.cv_index != cv_index:
            continue
        picks.append((obj.shape, obj.trans()))
    return picks


def _layer_name(layout, layer_index, metals, vias):
    """The metal or via a shape on `layer_index` belongs to: its draw layer
    exactly, else any datatype (pin, label) of a metal's GDS layer; None for
    anything else (poly, diffusion, markers)."""
    info = layout.get_info(layer_index)
    key = (info.layer, info.datatype)
    for name, spec in metals.items():
        if tuple(spec) == key:
            return name
    for vname, gno, dt, _a, _b in vias:
        if (gno, dt) == key:
            return vname
    return next((name for name, spec in metals.items() if spec[0] == info.layer), None)


def nets_of_selection(layout, cell, layers_json, picks):
    """(sorted net names, number of picks that reach no net -- or more than one).

    A pick's route tag names its net. Otherwise the pick is resolved on its
    OWN layer from its own polygon: a pin with another net's wire crossing it
    on the metal above still names its own net, and an L-shaped pin or a ring
    (whose bounding-box centre is off the shape) still resolves. A label
    text names the net it spells."""
    metals, labels, vias, _draw, _widths = ka.load_layers(layers_json)
    cond = by_root = None
    names, unresolved = set(), 0
    for shape, trans in picks:
        if not any(getattr(shape, kind)() for kind in _SHAPE_KINDS):
            continue
        tag = shape.property(ka.ROUTE_NET_PROP)
        if tag is not None:
            names.add(str(tag))
            continue
        if cond is None:                  # one connectivity index for the whole selection
            cond = ka.conductor_index(layout, cell, metals, vias)
            by_root = cond.labelled(layout, cell, labels)
        if shape.is_text():
            if shape.text_string in by_root.values():
                names.add(shape.text_string)
                continue
            region = db.Region((trans * shape.bbox()).enlarged(ka.EPS))
        else:
            region = db.Region(shape.polygon.transformed(trans))
        layer = _layer_name(layout, shape.layer, metals, vias)
        found = {by_root[r] for r in cond.touching(layer, region) if r in by_root} if layer else set()
        if len(found) == 1:
            names |= found
        else:
            unresolved += 1
    return sorted(names), unresolved


def click_on_selection(picks, x, y, tol):
    """Whether (x, y) -- top-cell database units -- is on (within `tol` of) a
    selected shape. The canvas menu opens only then: a right-click elsewhere
    is KLayout's own (it recentres the view)."""
    pt = db.Point(int(round(x)), int(round(y)))
    return any((trans * shape.bbox()).enlarged(int(tol)).contains(pt) for shape, trans in picks)


def delete_routing(layout, cell, nets):
    """{net: shapes removed} -- each net's router-made shapes in `cell`."""
    return {net: ka.rip_up_net(layout, cell, net) for net in nets}


def route_nets(layout, cell, layers_json, nets, router_bin, placement_json=None, layout_path=None):
    """{net: result}. Broken nets are routed together in one router pass, with
    the placement's matched and self-symmetric nets; nets already in one
    piece ("already_connected") or with no label ("not_found") are left
    alone. The router's full log is kept next to `layout_path` (its file),
    see ka.route_log_dir."""
    metals, labels, vias, _draw, _widths = ka.load_layers(layers_json)
    results, broken = {}, []
    for net in nets:
        pieces = len(ka.net_islands(layout, cell, metals, labels, vias, net)[0])
        if pieces == 0:
            results[net] = {"status": "not_found", "net": net}
        elif pieces == 1:
            results[net] = {"status": "already_connected", "net": net}
        else:
            broken.append(net)
    if broken:
        with tempfile.TemporaryDirectory() as work_dir:
            routed = ka.complete_nets_on_layout(
                layout, cell, layers_json, broken, router_bin, work_dir,
                # no debug corridor (layer 999/0): it carries no net tag, so
                # Delete routing could never take it out again
                show_corridor=False,
                symmetric_nets=ka.symmetric_nets_from_placement(placement_json),
                self_symmetric_nets=ka.self_symmetric_nets_from_placement(placement_json),
                layout_path=layout_path)
        for net in broken:
            results[net] = routed.get(net, {"status": "route_failed", "net": net})
    return results


def delete_summary(removed):
    text = f"Deleted {sum(removed.values())} routed shape(s) of {', '.join(sorted(removed))}"
    empty = sorted(net for net, k in removed.items() if k == 0)
    if empty:
        text += f"; none on {', '.join(empty)} (only router-made wires carry a net tag)"
    return text


def route_summary(results):
    """(text, True when nothing failed)."""
    status = {net: r.get("status") for net, r in results.items()}
    done = sorted(n for n, s in status.items() if s == "completed")
    same = sorted(n for n, s in status.items() if s == "already_connected")
    bad = sorted(f"{n} ({s})" for n, s in status.items() if s not in ("completed", "already_connected"))
    parts = [f"{len(done)} net(s) routed"]
    if same:
        parts.append(f"already connected: {', '.join(same)}")
    if bad:
        parts.append(f"not completed: {', '.join(bad)}")
    return "; ".join(parts), not bad


def run_action(layout, cell, action, nets, router_bin, layers_json, placement_json=None,
               layout_path=None):
    """(per-net result or None, status text, ok) of `action` ("route" or
    "delete") on `nets`. An exception (a router output that can't be read,
    ...) is reported in the text, not raised: the macros call this from a
    menu, where a raised error reaches nobody."""
    try:
        if action == "delete":
            result = delete_routing(layout, cell, nets)
            return result, delete_summary(result), True
        result = route_nets(layout, cell, layers_json, nets, router_bin, placement_json, layout_path)
        text, ok = route_summary(result)
        return result, text, ok
    except Exception as exc:                      # noqa: BLE001 -- shown to the user
        verb = "Route" if action == "route" else "Delete routing"
        return None, f"{verb} of {', '.join(nets)} failed: {type(exc).__name__}: {exc}", False


def gui_run(action, nets, router_bin, layers_json, title="Nets"):
    """Run `action` ("route" or "delete") on `nets` in KLayout's current view:
    checks first (an open layout, a selection, editor mode, the router), then
    one undo step, a status message (a dialog when something failed), and the
    Nets panel refreshed. Returns the per-net result, or None when nothing ran
    or it failed."""
    import pya  # only inside KLayout; the rest of the module is headless
    app = pya.Application.instance()
    view = pya.LayoutView.current()
    cv = view.active_cellview() if view is not None else None
    problem = None
    if cv is None or not cv.is_valid():
        problem = "No layout is open."
    elif not nets:
        problem = "Select shapes on the nets (or nets in the Nets panel) first."
    elif not app.is_editable():
        problem = ("The layout is open in viewer (read-only) mode; switch to editor mode "
                   "(the toolbar's left button, or start klayout with -e).")
    elif action == "route" and router_bin is None:
        problem = "hanan_router not found: put it on $PATH or set $HANAN_ROUTER_DIR."
    if problem:
        ka.say(problem)                       # every message also on stdout (the launcher's KLayout tab)
        pya.MessageBox.warning(title, problem, pya.MessageBox.Ok)
        return None
    if action == "route":
        ka.say(f"routing {', '.join(nets)}")
    view.transaction(("route " if action == "route" else "delete routing of ") + ", ".join(nets))
    try:
        result, text, ok = run_action(cv.layout(), cv.cell, action, nets, router_bin, layers_json,
                                      getattr(app, "_sfp_placement_json", None),
                                      layout_path=cv.filename() or None)
    finally:
        view.commit()
    if action == "route" and result:
        for line in ka.result_lines(result):
            ka.say(line)
    ka.say(text)
    if ok:
        app.main_window().message(text, 8000)
    else:
        pya.MessageBox.warning(title, text, pya.MessageBox.Ok)
    dock = getattr(app, "_arjita_net_dock", None)
    if dock is not None and dock.isVisible():
        app._arjita_net_panel.refresh()
    return result
