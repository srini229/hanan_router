"""Runs inside KLayout (check_net_context_menu.sh). Phase 1: open the
fixture, select one shape of the broken net N1, write out/ready, and wait.
Phase 2 (the runner right-clicked, picked Route Selected Nets in the popup,
then touched out/go): trigger the canvas context-menu items
and the Nets panel actions, record what happened in out/results.json, quit."""
import json
import os
import sys

import pya

OUT = os.environ["CHECK_OUT"]
GDS = os.environ["CHECK_GDS"]
REPO = os.environ["HANAN_ROUTER_DIR"]
sys.path.insert(0, os.path.join(REPO, "bin"))
import klayout_autocomplete as ka  # noqa: E402

app = pya.Application.instance()
mw = app.main_window()
mw.load_layout(GDS, 0)
view = pya.LayoutView.current()
cv = view.active_cellview()
ly, top = cv.layout(), cv.cell
lj = os.environ["HANAN_LAYERS_JSON"]


def pieces(net):
    metals, labels, vias, _d, _w = ka.load_layers(lj)
    return len(ka.net_islands(ly, top, metals, labels, vias, net)[0])


def tagged(net):
    return sum(1 for li in ly.layer_indexes() for s in top.shapes(li).each()
               if s.property(ka.ROUTE_NET_PROP) == net)


def select_n1_pad():
    m1 = ly.layer(68, 20)
    shape = next(s for s in top.shapes(m1).each() if s.bbox() == pya.Box(25000, 0, 26000, 1000))
    p = pya.ObjectInstPath()
    p.cv_index, p.top, p.layer, p.shape = cv.index(), top.cell_index(), m1, shape
    view.object_selection = [p]


def phase2():
    res = {"items": {"plugin": getattr(app, "_arjita_net_menu_factory", None) is not None,
                     "run": callable(getattr(app, "_arjita_ctx_run", None))}}
    res["before"] = BEFORE
    # the runner clicked "Route Selected Nets" in the real right-click popup
    res["after_popup_route"] = {"pieces": pieces("N1"), "tagged": tagged("N1")}
    app._arjita_ctx_run("delete")
    select_n1_pad()
    ly.write(os.path.join(OUT, "before_route.gds"))
    app._arjita_ctx_run("route")
    res["after_route"] = {"pieces": pieces("N1"), "tagged": tagged("N1")}
    ly.write(os.path.join(OUT, "after_route.gds"))
    select_n1_pad()
    app._arjita_ctx_run("delete")
    res["after_delete"] = {"pieces": pieces("N1"), "tagged": tagged("N1")}
    # the Nets panel: open it, select N1, Route then Delete routing
    pya.Macro(os.path.join(REPO, "klayout", "pymacros", "hanan_net_panel.lym")).run()
    panel = app._arjita_net_panel
    panel.list.clearSelection()
    panel.list.item(panel.names.index("N1")).setSelected(True)
    res["panel_has_context_menu"] = panel.list.contextMenuPolicy == pya.Qt.CustomContextMenu
    panel.route()
    res["panel_after_route"] = {"pieces": pieces("N1"), "tagged": tagged("N1")}
    panel.list.clearSelection()
    panel.list.item(panel.names.index("N1")).setSelected(True)
    panel.rip_up()
    res["panel_after_delete"] = {"pieces": pieces("N1"), "tagged": tagged("N1")}
    with open(os.path.join(OUT, "results.json"), "w") as f:
        json.dump(res, f, indent=1)
    app.exit(0)


def poll():
    if os.path.exists(os.path.join(OUT, "go")):
        timer.stop()
        phase2()


BEFORE = {"pieces": pieces("N1"), "tagged": tagged("N1")}
select_n1_pad()
# the menu opens only on a selected shape: zoom into N1's right pad so the
# runner's right-click anywhere in the view lands on it
view.zoom_box(pya.DBox(25.3, 0.3, 25.7, 0.7))
open(os.path.join(OUT, "ready"), "w").close()
timer = pya.QTimer(mw)
timer.interval = 200
timer.timeout(poll)
timer.start()
