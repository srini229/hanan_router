"""Locate what a KLayout Salt install of hanan_router ships, for the macros.

Salt puts <grain>/python on sys.path, so this module is importable only from a
Salt install; the macros import it in a try block and fall back to their usual
lookup ($PATH, $HANAN_ROUTER_DIR, $HANAN_LAYERS_JSON) when it is missing.

setup() does nothing if $HANAN_ROUTER_DIR is set, so a developer build always
wins. Otherwise it puts the bundled router for this platform first on $PATH,
points $HANAN_ROUTER_DIR at the bundled Python helpers, and defaults
$HANAN_LAYERS_JSON to the bundled SKY130 layer table.
"""
import os
import platform
import stat
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def platform_tag():
    """linux-x86_64, darwin-arm64, ... : the bin/ subfolder for this machine
    (macOS falls back to darwin-universal)."""
    if sys.platform.startswith("linux"):
        osname = "linux"
    elif sys.platform == "darwin":
        osname = "darwin"
    elif sys.platform.startswith("win"):
        osname = "windows"
    else:
        osname = sys.platform
    m = platform.machine().lower()
    m = {"amd64": "x86_64", "x64": "x86_64", "aarch64": "arm64"}.get(m, m)
    return f"{osname}-{m}"


def router():
    """The bundled router for this platform, made executable, or None."""
    name = "hanan_router.exe" if sys.platform.startswith("win") else "hanan_router"
    tag = platform_tag()
    universal = tag.split("-")[0] + "-universal"      # one macOS binary for both CPUs
    for t in (tag, universal):
        exe = os.path.join(ROOT, "bin", t, name)
        if os.path.isfile(exe):
            break
    else:
        return None
    if not os.access(exe, os.X_OK):        # a Salt download may drop the mode bits
        try:
            os.chmod(exe, os.stat(exe).st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
        except OSError:
            return None
    return exe


def layers_json():
    p = os.path.join(ROOT, "tech", "sky130.layers.json")
    return p if os.path.isfile(p) else None


def setup():
    """Make the macros find the bundled files (see the module docstring)."""
    if os.environ.get("HANAN_ROUTER_DIR"):
        return
    exe = router()
    if exe:
        d = os.path.dirname(exe)
        path = os.environ.get("PATH", "")
        if path.split(os.pathsep)[0] != d:
            os.environ["PATH"] = d + os.pathsep + path
    os.environ["HANAN_ROUTER_DIR"] = os.path.join(ROOT, "python")
    lj = layers_json()
    if lj:
        os.environ.setdefault("HANAN_LAYERS_JSON", lj)
