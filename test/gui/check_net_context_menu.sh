#!/bin/bash
# Real-KLayout check of the right-click net actions: Xvnc on a private
# display, a throwaway KLAYOUT_HOME holding only this repo's macros (the
# user's ~/.klayout is never written), a real right-click whose screenshot
# shows the two items, then the actions triggered and checked.
# Usage: test/gui/check_net_context_menu.sh [display number, default 61]
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
D=":${1:-61}"
OUT="$REPO/test/gui/out"
KH="$(mktemp -d)"
rm -rf "${OUT:?}"; mkdir -p "$OUT" "$KH/pymacros"
ln -s "$REPO/klayout/pymacros/hanan_net_context_menu.lym" "$KH/pymacros/"
# the user's settings hide the first-run tips dialog that would block startup
[ -f "$HOME/.klayout/klayoutrc" ] && cp "$HOME/.klayout/klayoutrc" "$KH/"
( cd "$REPO/test" && python3 -c "
import sys, test_klayout_net_actions as t
print(*t.build('$OUT'))" ) > "$OUT/fixture.txt"
GDS="$OUT/fx.gds"; LJ="$OUT/layers.json"

Xvnc "$D" -geometry 1280x900 -depth 24 -SecurityTypes None >/dev/null 2>&1 &
XP=$!
until DISPLAY="$D" xwininfo -root >/dev/null 2>&1; do sleep 0.2; done
DISPLAY="$D" KLAYOUT_HOME="$KH" HANAN_ROUTER_DIR="$REPO" HANAN_LAYERS_JSON="$LJ" \
  CHECK_OUT="$OUT" CHECK_GDS="$GDS" \
  klayout -e -rr "$REPO/test/gui/net_context_menu_check.py" > "$OUT/klayout.log" 2>&1 &
KP=$!
for i in $(seq 1 150); do [ -f "$OUT/ready" ] && break; sleep 0.2; done
sleep 1
# a real right-click in the middle of the layout view, then a screenshot
DISPLAY="$D" python3 - <<'EOF'
import time
from Xlib import X, display
from Xlib.ext import xtest
d = display.Display()
root = d.screen().root
root.warp_pointer(495, 450)   # inside the layout view; N1's pad is selected
d.sync()
xtest.fake_input(d, X.ButtonPress, 3); d.sync()
xtest.fake_input(d, X.ButtonRelease, 3); d.sync()
time.sleep(1.0)
EOF
DISPLAY="$D" import -window root "$OUT/context_menu.png"
# pick "Route Selected Nets": the popup opens at the cursor, its first item
# just below and right of it
DISPLAY="$D" python3 - <<'EOF'
import time
from Xlib import X, display
from Xlib.ext import xtest
d = display.Display()
root = d.screen().root
root.warp_pointer(495 + 60, 450 + 13)
d.sync(); time.sleep(0.3)
xtest.fake_input(d, X.ButtonPress, 1); d.sync()
xtest.fake_input(d, X.ButtonRelease, 1); d.sync()
time.sleep(5.0)   # routing runs in KLayout
EOF
touch "$OUT/go"
for i in $(seq 1 600); do [ -f "$OUT/results.json" ] && break; sleep 0.2; done
sleep 1
kill "$KP" 2>/dev/null; kill "$XP" 2>/dev/null
rm -rf "${KH:?}"
python3 - "$OUT/results.json" <<'EOF'
import json, sys
r = json.load(open(sys.argv[1]))
print(json.dumps(r, indent=1))
ok = (all(r["items"].values())
      and r["before"]["pieces"] == 2
      and r["after_popup_route"]["pieces"] == 1
      and r["after_route"]["pieces"] == 1 and r["after_route"]["tagged"] >= 1
      and r["after_delete"]["pieces"] == 2 and r["after_delete"]["tagged"] == 0
      and r["panel_has_context_menu"]
      and r["panel_after_route"]["pieces"] == 1
      and r["panel_after_delete"]["tagged"] == 0)
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
EOF
