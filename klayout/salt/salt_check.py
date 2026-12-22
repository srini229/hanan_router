# Check an installed hanan_router Salt package from inside KLayout:
#   KLAYOUT_HOME=<home with salt/hanan_router> klayout -b -r klayout/salt/salt_check.py
# It checks that KLayout put the package on sys.path, that hanan_salt finds the
# bundled router and layer table, then runs test/test_klayout_gui_complete.py
# against the bundled router and the bundled helper modules.
import os
import sys
import unittest

here = os.path.dirname(os.path.abspath(__file__))
import hanan_salt                           # ImportError: the package is not installed
print("package root :", hanan_salt.ROOT)
print("platform     :", hanan_salt.platform_tag())
exe = hanan_salt.router()
print("router       :", exe)
assert exe, "no bundled router for this platform"
hanan_salt.setup()
print("layers.json  :", os.environ.get("HANAN_LAYERS_JSON"))
import klayout_autocomplete                 # cache the bundled helper before the test imports it
assert klayout_autocomplete.__file__.startswith(hanan_salt.ROOT), klayout_autocomplete.__file__
print("helpers      :", os.path.dirname(klayout_autocomplete.__file__))

sys.path.insert(0, os.path.join(here, "..", "..", "test"))
import test_klayout_gui_complete as t
t.ROUTER = exe
r = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromModule(t))
print("SALT_CHECK", "OK" if r.wasSuccessful() else "FAILED")
