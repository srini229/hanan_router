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


def nets_of_selection(layout, cell, layers_json, picks):
    """(sorted net names, number of picks that reach no net)."""
    metals, labels, vias, _draw, _widths = ka.load_layers(layers_json)
    names, unresolved = set(), 0
    for shape, trans in picks:
        if not any(getattr(shape, kind)() for kind in _SHAPE_KINDS):
            continue
        tag = shape.property(ka.ROUTE_NET_PROP)
        if tag is not None:
            names.add(str(tag))
            continue
        c = (trans * shape.bbox()).center()
        net = ka.net_name_for_point(layout, cell, metals, labels, vias, c.x, c.y)
        if net is None:
            unresolved += 1
        else:
            names.add(net)
    return sorted(names), unresolved


def delete_routing(layout, cell, nets):
    """{net: shapes removed} -- each net's router-made shapes in `cell`."""
    return {net: ka.rip_up_net(layout, cell, net) for net in nets}


def route_nets(layout, cell, layers_json, nets, router_bin, placement_json=None):
    """{net: result}. Broken nets are routed together in one router pass, with
    the placement's matched and self-symmetric nets; nets already in one
    piece ("already_connected") or with no label ("not_found") are left
    alone."""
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
                symmetric_nets=ka.symmetric_nets_from_placement(placement_json),
                self_symmetric_nets=ka.self_symmetric_nets_from_placement(placement_json))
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


def gui_run(action, nets, router_bin, layers_json, title="Nets"):
    """Run `action` ("route" or "delete") on `nets` in KLayout's current view:
    checks first (an open layout, a selection, editor mode, the router), then
    one undo step, a status message (a dialog when routing left something
    undone), and the Nets panel refreshed. Returns the per-net result, or
    None when nothing ran."""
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
        pya.MessageBox.warning(title, problem, pya.MessageBox.Ok)
        return None
    layout, cell = cv.layout(), cv.cell
    view.transaction(("route " if action == "route" else "delete routing of ") + ", ".join(nets))
    try:
        if action == "delete":
            result = delete_routing(layout, cell, nets)
            text, ok = delete_summary(result), True
        else:
            result = route_nets(layout, cell, layers_json, nets, router_bin,
                                getattr(app, "_sfp_placement_json", None))
            text, ok = route_summary(result)
    finally:
        view.commit()
    if ok:
        app.main_window().message(text, 8000)
    else:
        pya.MessageBox.warning(title, text, pya.MessageBox.Ok)
    dock = getattr(app, "_arjita_net_dock", None)
    if dock is not None and dock.isVisible():
        app._arjita_net_panel.refresh()
    return result
