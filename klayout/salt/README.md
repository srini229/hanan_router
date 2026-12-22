# KLayout Salt package

Builds the `hanan_router` Salt package (a "grain"): the macros of `../pymacros`,
the helper modules they import, a router build per platform and the SKY130
layer table. Installed, the Sky130 menu works with no environment variables;
`$HANAN_ROUTER_DIR` (your own build) and `$HANAN_LAYERS_JSON` (another
technology) still override the bundled files.

    klayout/salt/build_linux.sh            # on Linux: fully static x86-64 binary
    klayout/salt/build_macos.sh            # on a Mac: needs `brew install gcc boost`
    # copy each build into klayout/salt/build/<os-arch>/ on one machine, then
    klayout/salt/make_grain.sh /tmp/grain/hanan_router 0.1.0 sky130.layers.json

The last argument is the router's SKY130 layer table that goes into the package;
left out, `$HANAN_LAYERS_JSON` names it.

Try it without touching your own KLayout setup:

    H=$(mktemp -d); mkdir -p $H/salt; cp -r /tmp/grain/hanan_router $H/salt/
    KLAYOUT_HOME=$H klayout -b -r klayout/salt/salt_check.py   # headless check
    KLAYOUT_HOME=$H klayout -e design.gds                      # the real thing

To install for good, copy the grain into `~/.klayout/salt/`, or publish it: put
the grain at the root of a public git repository and register its URL with the
KLayout Salt index, after which it appears in Tools > Manage Packages.

Linux: `build_linux.sh` links glibc statically (`musl` builds in an Alpine
container instead, about 15% slower). Neither binary needs a shared library;
both run on CentOS 7 through Debian 13 and Alpine. Built for x86-64-v2, not
-march=native.

macOS: one universal binary (Apple silicon and Intel, macOS 12+) built with
Apple clang; it links only the system libc++ and libSystem. Its routes match
the Linux build: the router used to leave the order of equal-cost pattern pairs
to std::sort, which libc++ and libstdc++ break differently, and now uses
std::stable_sort there (Router.cpp, Net.cpp, Placement.cpp).
