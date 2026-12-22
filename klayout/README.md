# KLayout integration

Python macros that route from inside the KLayout GUI with `hanan_router`:

- `pymacros/hanan_complete_net.lym` -- **Complete Net** (Ctrl+Shift+M): select a
  shape on a broken net and route that net. Optionally follows a corridor drawn
  as a Path on layer 996/0, with a pitch (corridor width) and a guide weight
  (pull toward the drawn line).
- `pymacros/hanan_complete_all_nets.lym` -- **Route All Nets**: every broken net
  in the open hierarchy, each picking the nearest drawn corridor, if any.
- `pymacros/hanan_net_panel.lym` -- **Nets Panel** (Ctrl+Shift+N): every
  labelled net, broken ones first. Right-click on the selected nets: **Route**
  or **Delete routing** (the router-made wires only).
- `pymacros/hanan_net_context_menu.lym` -- runs at startup. Select shapes on
  the nets (a pin, a label, a routed segment), then right-click in the layout:
  **Route Selected Nets** or **Delete Routing of Selected Nets**. A routed
  segment names its net by its tag, so it works even when cut off from every
  label. KLayout 0.30 has no right-click menu on the layout itself, so a
  plugin pops this one up; without a selection a right-click is left to
  KLayout.

All are thin: the logic is `bin/klayout_autocomplete.py` and
`bin/klayout_net_actions.py` in this repo, which
`test/test_klayout_gui_complete.py` and `test/test_klayout_net_actions.py`
test headlessly.

## Install

    ./klayout/install.sh          # symlinks the macros into ~/.klayout/pymacros
    ./klayout/install.sh --copy   # or copy them instead

Then restart KLayout (or Macros > Macro Development > reload). The macros appear
under the **Sky130** menu; open the layout in editor mode (`klayout -e`).

`test/gui/check_net_context_menu.sh` checks the right-click entries in a real
KLayout on a private display (Xvnc, python-xlib, ImageMagick `import`): a real
right-click opens the menu, its Route item routes the net, and the canvas and
Nets panel actions route and delete as expected.

## Locating the router

The macros do not hard-code any path. In the environment KLayout is launched
from:

- `hanan_router` on `$PATH` is used if found; otherwise
- `$HANAN_ROUTER_DIR` must name the directory containing `hanan_router`
  (the repo root after `make`, or wherever it was installed).

`klayout_autocomplete.py` is looked up in `$HANAN_ROUTER_DIR/bin`, then next to
the router binary (`<dir>/bin/` or `<dir>/`).

`$HANAN_LAYERS_JSON` names the technology's layers.json (the file `-d` takes);
it defaults to `tech/sky130.layers.json` of the checkout the helpers are in.

Set these where KLayout will see them, e.g. in the shell that starts it, or a
wrapper:

    export HANAN_ROUTER_DIR=/path/to/hanan_router
    export HANAN_LAYERS_JSON=/path/to/sky130.layers.json
    klayout -e design.gds
