#!/usr/bin/env python3
"""A run that -deadline cuts short says which nets it left open.

Past the deadline no search starts. The router took the answer of the search before it for each wire it then
skipped, so after a wire that routed every later net was counted as routed too: an LDO came back with
"unrouted=0" and VIN, GND and two more nets in pieces, and a rip-up kept what it could not route again."""
import os
import re
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROUTER = os.environ.get("HANAN_ROUTER", os.path.join(HERE, "..", "hanan_router"))
CASE = os.path.join(HERE, "sym_order")


def run(deadline, out, *more):
    """(names of the nets a wire of which was skipped in the last routing, open nets, the log) of a run."""
    f = lambda n: os.path.join(CASE, n)
    with open(os.path.join(out, "log"), "w", encoding="utf-8") as so:
        subprocess.run([ROUTER, "-v", "1", "-d", f("layers.json"), "-p", f("netlist.json"), "-l", f("cell.lef"),
                        "-ndr", f("ndr.json"), "-uu", "1000", "-rsmt", "-escapepitch", "0", "-reorder", "0",
                        "-deadline", str(deadline), "-o", out + "/", *more],
                       cwd=out, stdout=so, stderr=subprocess.STDOUT, check=True)
    log = ""
    for n in ("route.log", "log"):
        if os.path.exists(os.path.join(out, n)):
            with open(os.path.join(out, n), encoding="utf-8") as fh:
                log += fh.read()
    last = log[log.rindex("ROUTING_ORDER"):]
    skipped = set(re.findall(r"deadline reached; not routing (\w+?)__", last))
    return skipped, set(re.findall(r"OPEN NET: (\S+)", log)), log


@unittest.skipUnless(os.access(ROUTER, os.X_OK), "router not built")
class DeadlineOpenNets(unittest.TestCase):
    def test_every_net_with_a_skipped_wire_is_open(self):
        cut = 0
        for deadline in (0.02, 0.05, 0.1, 0.2, 0.3, 0.45, 0.6, 0.8):
            with self.subTest(deadline=deadline), tempfile.TemporaryDirectory() as out:
                skipped, opened, log = run(deadline, out)
                cut += bool(skipped) and "sol found" in log
                self.assertLessEqual(skipped, opened)
        self.assertTrue(cut, "no deadline fell inside the routing: the test checked nothing")


if __name__ == "__main__":
    unittest.main()
