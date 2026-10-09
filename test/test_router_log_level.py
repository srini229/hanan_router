#!/usr/bin/env python3
"""The router's console output is its results; the detail is one setting away
and every run's whole log is kept.

- hanan_router logs at level 0 (results) unless -v / $HANAN_VERBOSE raises it:
  a level-0 run of a small fixture is a handful of lines.
- run_router passes $HANAN_VERBOSE (or its `verbose` argument) to the router.
- run_router keeps each run's route.log / err.log, which otherwise go with the
  temporary work folder, under route_log_dir() and prints one
  "route: full router log: <path>" line.
A fake router (a Python script) stands in for the binary where its output is
not the point."""
import io
import os
import re
import shutil
import subprocess
import sys
import tempfile
import textwrap
import time
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "bin"))
import klayout_autocomplete as ka  # noqa: E402

ROUTER = os.path.join(HERE, "..", "hanan_router")

# Writes its level and some lines like hanan_router (cout/cerr to route.log and
# err.log in its cwd) and one line on its own stdout.
FAKE_ROUTER = textwrap.dedent("""\
    #!{python}
    import os, sys
    with open("route.log", "w") as log:
        log.write("level=%s\\n" % os.environ.get("HANAN_VERBOSE", "unset"))
        for i in range(5):
            log.write("route line %d\\n" % i)
    with open("err.log", "w") as err:
        err.write("err line\\n")
    print("own stdout line", flush=True)
    sys.exit(int(os.environ.get("FAKE_RC", "0")))
    """)

STAMPED = re.compile(r"^\d{8}-\d{6}-(.+?)(-\d+)?\.log$")


class _FakeRouterCase(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.d, True)
        self.router = os.path.join(self.d, "fake_router")
        with open(self.router, "w") as f:
            f.write(FAKE_ROUTER.format(python=sys.executable))
        os.chmod(self.router, 0o755)
        self.work = os.path.join(self.d, "work")
        os.makedirs(self.work)
        self.logs = os.path.join(self.d, "logs")

    def run_router(self, **kw):
        seen = []
        kw.setdefault("log_dir", self.logs)
        buf = io.StringIO()
        with mock.patch.object(sys, "stdout", buf):
            run = ka.run_router(self.router, "l", "p", "x", "n", self.work, 1000, "N1",
                                echo=seen.append, **kw)
        return run, seen, buf.getvalue()


class VerbosityPassThrough(_FakeRouterCase):
    def test_default_leaves_the_router_at_its_own_default(self):
        env = {k: v for k, v in os.environ.items() if k != "HANAN_VERBOSE"}
        with mock.patch.dict(os.environ, env, clear=True):
            _, seen, _ = self.run_router()
        self.assertIn("level=unset", seen)

    def test_hanan_verbose_in_the_environment_reaches_the_router(self):
        with mock.patch.dict(os.environ, {"HANAN_VERBOSE": "2"}):
            _, seen, _ = self.run_router()
        self.assertIn("level=2", seen)

    def test_the_verbose_argument_wins(self):
        with mock.patch.dict(os.environ, {"HANAN_VERBOSE": "2"}):
            _, seen, _ = self.run_router(verbose=1)
        self.assertIn("level=1", seen)


class FullLogKept(_FakeRouterCase):
    def test_log_is_kept_and_its_path_printed(self):
        run, seen, out = self.run_router(log_tag="latch_fast")
        rc, log, _def, _lef = run                   # still unpacks as before
        self.assertEqual(rc, 0)
        self.assertTrue(run.log_path and os.path.isfile(run.log_path), run.log_path)
        self.assertEqual(os.path.dirname(run.log_path), self.logs)
        self.assertEqual(STAMPED.match(os.path.basename(run.log_path)).group(1), "latch_fast")
        kept = open(run.log_path).read()
        for line in ("level=", "route line 4", "err line", "own stdout line"):
            self.assertIn(line, kept)
        self.assertIn(f"route: full router log: {run.log_path}\n", out)
        self.assertEqual(log, "".join(line + "\n" for line in seen))   # the returned log as before

    def test_a_failing_run_keeps_its_log_too(self):
        with mock.patch.dict(os.environ, {"FAKE_RC": "3"}):
            run, _, out = self.run_router()
        self.assertEqual(run[0], 3)
        self.assertIn("route line 0", open(run.log_path).read())
        self.assertIn("full router log:", out)

    def test_runs_in_the_same_second_do_not_overwrite_each_other(self):
        paths = {self.run_router(log_tag="c")[0].log_path for _ in range(3)}
        self.assertEqual(len(paths), 3)

    def test_unwritable_folder_falls_back_to_the_cache(self):
        blocker = os.path.join(self.d, "file")
        open(blocker, "w").close()                 # a file where the folder should go
        cache = os.path.join(self.d, "cache")
        with mock.patch.dict(os.environ, {"XDG_CACHE_HOME": cache}):
            run, _, _ = self.run_router(log_dir=os.path.join(blocker, "logs"))
        self.assertEqual(os.path.dirname(run.log_path), os.path.join(cache, "hanan_router", "logs"))

    def test_old_logs_are_pruned(self):
        os.makedirs(self.logs)
        for i in range(ka.ROUTE_LOGS_KEPT + 5):
            p = os.path.join(self.logs, f"20200101-0000{i:02d}-old.log")
            open(p, "w").close()
            os.utime(p, (1e9 + i, 1e9 + i))
        open(os.path.join(self.logs, "notes.txt"), "w").close()   # not ours: left alone
        run, _, _ = self.run_router()
        names = os.listdir(self.logs)
        self.assertEqual(len([n for n in names if n.endswith(".log")]), ka.ROUTE_LOGS_KEPT)
        self.assertIn(os.path.basename(run.log_path), names)
        self.assertIn("notes.txt", names)


class LogFolder(unittest.TestCase):
    def setUp(self):
        self.env = {k: v for k, v in os.environ.items() if k != ka.ROUTE_LOG_DIR_ENV}

    def test_next_to_the_layout(self):
        with mock.patch.dict(os.environ, self.env, clear=True):
            self.assertEqual(ka.route_log_dir("/a/b/top.gds"), "/a/b/arjita_work/route_logs")

    def test_inside_an_arjita_work_tree_no_second_one(self):
        with mock.patch.dict(os.environ, self.env, clear=True):
            self.assertEqual(ka.route_log_dir("/a/arjita_work/x/latch/latch.gds"),
                             "/a/arjita_work/x/latch/route_logs")

    def test_unsaved_layout_goes_to_the_cache(self):
        with mock.patch.dict(os.environ, dict(self.env, XDG_CACHE_HOME="/c"), clear=True):
            self.assertEqual(ka.route_log_dir(None), "/c/hanan_router/logs")
            self.assertEqual(ka.route_log_dir(""), "/c/hanan_router/logs")

    def test_environment_override(self):
        with mock.patch.dict(os.environ, {ka.ROUTE_LOG_DIR_ENV: "/elsewhere"}):
            self.assertEqual(ka.route_log_dir("/a/b/top.gds"), "/elsewhere")


@unittest.skipUnless(os.access(ROUTER, os.X_OK), "hanan_router not built")
class LevelZeroIsShort(unittest.TestCase):
    """The real router on a small fixture: level 0 is a few lines, -v 1 many more."""

    # measured 2026-10-09: 9 lines at level 0, 70 at -v 1 (escblock); 27,965 -> 35
    # for a Route All Nets on the dac6 latch cell
    MAX_LEVEL0_LINES = 20

    def route(self, level):
        work = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, work, True)
        env = {k: v for k, v in os.environ.items() if k != "HANAN_VERBOSE"}
        if level is not None:
            env["HANAN_VERBOSE"] = str(level)
        subprocess.run([os.path.abspath(ROUTER), "-d", os.path.join(HERE, "layers.json"),
                        "-p", os.path.join(HERE, "escblock.netlist.json"),
                        "-l", os.path.join(HERE, "escblock.lef"),
                        "-ndr", os.path.join(HERE, "escblock_ndr.json"), "-o", "./"],
                       cwd=work, env=env, check=True, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, timeout=120)
        return open(os.path.join(work, "route.log")).read().splitlines()

    def test_level_zero_is_the_results(self):
        lines = self.route(None)
        self.assertLess(len(lines), self.MAX_LEVEL0_LINES, "\n".join(lines))
        text = "\n".join(lines)
        for must in ("Effective settings", "ROUTE_SUMMARY module=ESCB_CONC_0 nets=1 unrouted=0",
                     "WIRELENGTH NET ESCB_CONC_0 A", "DRC_SUMMARY", "RUNTIME"):
            self.assertIn(must, text)
        for never in ("routing : ", "num src :", "runtime :", "sol found", "Reading LEF"):
            self.assertNotIn(never, text)

    def test_hanan_verbose_raises_it(self):
        quiet, detail = self.route(0), self.route(1)
        self.assertGreater(len(detail), 3 * len(quiet))
        self.assertTrue(any(l.startswith("routing : ") for l in detail))


@unittest.skipUnless(os.access(ROUTER, os.X_OK), "hanan_router not built")
class RouteAllNetsOnALayout(unittest.TestCase):
    """complete_nets_on_layout, as Route All Nets calls it: the console gets the
    router's results, the full log lands beside the layout file."""

    def setUp(self):
        import klayout.db as db
        from test_klayout_corridor import STRAIGHT_FAR, ZIGZAG, build_fixture
        from test_klayout_gui_complete import LAYERS
        import json
        self.db = db
        self.d = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.d, True)
        self.layers = os.path.join(self.d, "layers.json")
        with open(self.layers, "w") as f:
            json.dump(LAYERS, f)
        self.gds = os.path.join(self.d, "design", "f.gds")
        os.makedirs(os.path.dirname(self.gds))
        build_fixture(self.gds, [STRAIGHT_FAR, ZIGZAG])

    def route(self, **kw):
        ly = self.db.Layout()
        ly.read(self.gds)
        work = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, work, True)
        env = {k: v for k, v in os.environ.items()
               if k not in (ka.ROUTE_LOG_DIR_ENV, "HANAN_VERBOSE")}
        buf = io.StringIO()
        with mock.patch.dict(os.environ, env, clear=True), mock.patch.object(sys, "stdout", buf):
            res = ka.complete_nets_on_layout(ly, ly.top_cell(), self.layers, ["A", "B"], ROUTER,
                                             work, layout_path=self.gds, **kw)
        return res, buf.getvalue().splitlines()

    def test_results_on_the_console_full_log_beside_the_layout(self):
        res, out = self.route()
        for n in ("A", "B"):
            self.assertEqual(res[n]["status"], "completed", res[n])
        router_lines = [l for l in out if l.startswith("hanan_router: ")]
        self.assertLess(len(router_lines), LevelZeroIsShort.MAX_LEVEL0_LINES, "\n".join(out))
        self.assertTrue(any("ROUTE_SUMMARY" in l for l in router_lines), out)
        log_path = res["log_path"]
        self.assertEqual(os.path.dirname(log_path),
                         os.path.join(self.d, "design", "arjita_work", "route_logs"))
        self.assertEqual(STAMPED.match(os.path.basename(log_path)).group(1), "TOP")
        self.assertIn(f"route: full router log: {log_path}", out)
        self.assertIn("ROUTE_SUMMARY", open(log_path).read())

    def test_verbose_brings_the_detail_back(self):
        quiet, _ = self.route()
        detail, _ = self.route(verbose=1)
        nq = len(open(quiet["log_path"]).read().splitlines())
        nd = len(open(detail["log_path"]).read().splitlines())
        self.assertGreater(nd, 3 * nq)
        self.assertIn("routing : ", open(detail["log_path"]).read())


if __name__ == "__main__":
    unittest.main()
