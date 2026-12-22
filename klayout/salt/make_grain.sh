#!/bin/sh
# Assemble the hanan_router KLayout Salt package (a "grain") from this repo.
#   <out>/grain.xml        package description
#   <out>/pymacros/        the KLayout macros
#   <out>/python/          the helpers they import, and hanan_salt.py (Salt puts
#                          this folder on sys.path)
#   <out>/bin/<os-arch>/   one router build per platform, from klayout/salt/build/
#   <out>/tech/            sky130.layers.json
# usage: klayout/salt/make_grain.sh <out> [version] [layers.json]
set -e
here=$(cd "$(dirname "$0")/../.." && pwd)
out=$1; ver=${2:-0.1.0}
# the layer table: the third argument, else $HANAN_LAYERS_JSON, else the one in
# the sky130-benchmarks tree at $SKY130_BENCH
lj=${3:-${HANAN_LAYERS_JSON:-${SKY130_BENCH:+$SKY130_BENCH/bench/primitives/lib/sky130.layers.json}}}
[ -n "$out" ] || { echo "usage: $0 <out> [version] [layers.json]" >&2; exit 1; }
[ -n "$lj" ] || { echo "no layer table: give layers.json as the third argument, or set \$HANAN_LAYERS_JSON" >&2; exit 1; }
[ -f "$lj" ] || { echo "layer table not found: $lj" >&2; exit 1; }
rm -rf "$out"; mkdir -p "$out/pymacros" "$out/python" "$out/bin" "$out/tech"
cp "$here"/klayout/pymacros/*.lym "$out/pymacros/"
cp "$here"/klayout/salt/python/hanan_salt.py "$out/python/"
for f in klayout_autocomplete klayout_net_actions gen_pwr_grid lyt_layers; do
  cp "$here/bin/$f.py" "$out/python/"
done
cp "$lj" "$out/tech/sky130.layers.json"
plats=""
for d in "$here"/klayout/salt/build/*/; do
  t=$(basename "$d"); [ -f "$d/hanan_router" ] || continue
  mkdir -p "$out/bin/$t"; cp "$d/hanan_router" "$out/bin/$t/"; chmod 755 "$out/bin/$t/hanan_router"
  plats="$plats${plats:+, }$t"
done
[ -n "$plats" ] || { echo "no router builds in klayout/salt/build/: run build_linux.sh / build_macos.sh" >&2; exit 1; }
sed "s/@VERSION@/$ver/; s/@PLATFORMS@/$plats/" "$here/klayout/salt/grain.xml.in" > "$out/grain.xml"
cp "$here/LICENSE.md" "$out/"
echo "grain in $out ($plats)"
