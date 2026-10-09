#!/usr/bin/env python3
"""The router's log reaches KLayout's stdout while it routes (the Arjita
launcher's KLayout tab shows that stdout): bin/klayout_autocomplete.py's
run_router echoes the router's own stdout/stderr and the route.log / err.log it
writes in its working directory, line by line as they come, as
"hanan_router: <line>"; say() prints "route: <text>" lines and never raises.
A fake router (a Python script) stands in for the binary."""
import io
import os
import sys
import tempfile
import textwrap
import threading
import time
import types
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "bin"))
import klayout_autocomplete as ka  # noqa: E402
import klayout_net_actions as na  # noqa: E402

# Writes like hanan_router: its cout/cerr go to route.log/err.log in its cwd
# (truncated on open); a little on its own stdout.  Then waits for "go".
FAKE_ROUTER = textwrap.dedent("""\
    #!{python}
    import os, sys, time
    print("pipe line 1", flush=True)
    time.sleep(0.4)                     # a stale route.log would be read meanwhile
    log = open("route.log", "w")
    err = open("err.log", "w")
    log.write("log line 1\\n"); log.flush()
    err.write("err line 1\\n"); err.flush()
    log.write("partial"); log.flush()
    t = time.time()
    while not os.path.exists("go") and time.time() - t < 20:
        time.sleep(0.02)
    log.write(" then done\\nlast without newline"); log.close(); err.close()
    sys.stderr.write("stderr line\\n")
    print("pipe line 2 \\xe9", flush=True)
    sys.exit(int(os.environ.get("FAKE_RC", "0")))
    """)


class RunRouterStreams(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.router = os.path.join(self.d, "fake_router")
        with open(self.router, "w") as f:
            f.write(FAKE_ROUTER.format(python=sys.executable))
        os.chmod(self.router, 0o755)
        self.work = os.path.join(self.d, "work")
        os.makedirs(self.work)

    def run_router(self, echo, go_when=None):
        """run_router in a thread; `go` is written once go_when(echoed) holds."""
        out = {}

        def target():
            out["r"] = ka.run_router(self.router, "layers.json", "p.json", "x.lef", "ndr.json",
                                     self.work, 1000, "N1", echo=echo)
        th = threading.Thread(target=target)
        th.start()
        return th, out

    def go(self):
        open(os.path.join(self.work, "go"), "w").close()

    def wait(self, cond, s=10):
        t = time.time()
        while not cond() and time.time() - t < s:
            time.sleep(0.02)
        return cond()

    def test_lines_are_echoed_while_the_router_runs(self):
        seen = []
        th, out = self.run_router(seen.append)
        try:
            self.assertTrue(self.wait(lambda: {"pipe line 1", "log line 1", "err line 1"} <= set(seen)), seen)
            self.assertTrue(th.is_alive())                     # the router still runs
            self.assertNotIn("partial", seen)                  # a line is echoed once it is complete
        finally:
            self.go()
            th.join(30)
        rc, log, routed_def, debug_lef = out["r"]
        self.assertEqual(rc, 0)
        for line in ("partial then done", "last without newline", "stderr line", "pipe line 2 é"):
            self.assertIn(line, seen)
        self.assertEqual(log, "".join(line + "\n" for line in seen))   # the log is what was echoed
        self.assertEqual(routed_def, os.path.join(self.work, "route_out", "TOP_CONC_0.def"))
        self.assertEqual(debug_lef, os.path.join(self.work, "net_TOP_CONC_0_N1.lef"))

    def test_a_stale_log_from_an_earlier_run_is_never_echoed(self):
        for name in ("route.log", "err.log"):
            with open(os.path.join(self.work, name), "w") as f:
                f.write("STALE\n" * 50)
        seen = []
        self.go()
        th, out = self.run_router(seen.append)
        th.join(30)
        self.assertFalse([s for s in seen if "STALE" in s], seen)
        self.assertNotIn("STALE", out["r"][1])

    def test_a_failing_router_still_returns_its_log(self):
        seen = []
        self.go()
        with mock.patch.dict(os.environ, {"FAKE_RC": "3"}):
            th, out = self.run_router(seen.append)
            th.join(30)
        rc, log = out["r"][:2]
        self.assertEqual(rc, 3)
        self.assertIn("log line 1\n", log)
        self.assertIn("stderr line\n", log)

    def test_default_echo_prints_hanan_router_lines(self):
        self.go()
        buf = io.StringIO()
        with mock.patch.object(sys, "stdout", buf):
            rc, log = ka.run_router(self.router, "l", "p", "x", "n", self.work, 1000, "N1")[:2]
        lines = buf.getvalue().splitlines()
        self.assertIn("hanan_router: log line 1", lines)
        self.assertIn("hanan_router: pipe line 1", lines)
        self.assertEqual(rc, 0)

    def test_a_closed_stdout_never_fails_the_route(self):
        self.go()
        closed = io.StringIO()
        closed.close()
        with mock.patch.object(sys, "stdout", closed):
            rc, log = ka.run_router(self.router, "l", "p", "x", "n", self.work, 1000, "N1")[:2]
        self.assertEqual(rc, 0)
        self.assertIn("log line 1\n", log)

    def test_the_router_gets_its_cwd_and_debug_net(self):
        script = os.path.join(self.d, "env_router")
        with open(script, "w") as f:
            f.write(f"#!{sys.executable}\nimport os\n"
                    "print(os.getcwd(), os.environ.get('HANAN_DEBUG_NET'), flush=True)\n")
        os.chmod(script, 0o755)
        seen = []
        ka.run_router(script, "l", "p", "x", "n", self.work, 1000, "N7", echo=seen.append)
        self.assertEqual(seen, [f"{os.path.realpath(self.work)} N7"])


class BrokenPipeOut(io.StringIO):
    def write(self, s):
        raise BrokenPipeError(32, "Broken pipe")


class Say(unittest.TestCase):
    def test_each_line_is_prefixed_and_flushed(self):
        buf = io.StringIO()
        with mock.patch.object(sys, "stdout", buf):
            ka.say("one\n\ntwo")                               # a blank line is left out
            ka.say("three", prefix="pwr-grid")
        self.assertEqual(buf.getvalue(), "route: one\nroute: two\npwr-grid: three\n")

    def test_a_closed_or_broken_stdout_is_ignored(self):
        closed = io.StringIO()
        closed.close()
        for out in (closed, BrokenPipeOut(), None):
            with mock.patch.object(sys, "stdout", out):
                ka.say("nobody hears this")                     # no exception


class ResultLines(unittest.TestCase):
    def test_one_line_per_net_and_a_pointer_for_a_failed_one(self):
        results = {
            "A": {"status": "completed", "net": "A", "islands_before": 3, "islands_after": 1,
                  "shapes_inserted": 7},
            "B": {"status": "still_broken", "net": "B", "islands_before": 3, "islands_after": 2,
                  "shapes_inserted": 2},
            "C": {"status": "route_failed", "net": "C", "log": "x" * 5000},
            "D": {"status": "already_connected", "net": "D"},
            "E": {"status": "not_found", "net": "E"},
            "layout": object(), "log": "the whole log",
        }
        self.assertEqual(ka.result_lines(results), [
            "A: completed (3 pieces -> 1, 7 shape(s) added)",
            "B: still broken (3 pieces -> 2, 2 shape(s) added)",
            "C failed (see hanan_router lines above)",
            "D: already connected",
            "E: not found (no net-name label)",
        ])


class FakeBox:
    Ok = 1
    warnings = []

    @classmethod
    def warning(cls, title, text, buttons):
        cls.warnings.append(text)


class NetActionsSay(unittest.TestCase):
    def test_a_refused_action_is_also_on_stdout(self):
        FakeBox.warnings = []
        fake = types.SimpleNamespace(
            Application=types.SimpleNamespace(instance=lambda: types.SimpleNamespace()),
            LayoutView=types.SimpleNamespace(current=lambda: None),
            MessageBox=FakeBox)
        buf = io.StringIO()
        with mock.patch.dict(sys.modules, {"pya": fake}), mock.patch.object(sys, "stdout", buf):
            self.assertIsNone(na.gui_run("route", ["N1"], "/bin/true", "layers.json"))
        self.assertEqual(FakeBox.warnings, ["No layout is open."])
        self.assertEqual(buf.getvalue(), "route: No layout is open.\n")


if __name__ == "__main__":
    unittest.main()
