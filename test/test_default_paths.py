"""The scripts and KLayout macros find the sky130 layer table inside the checkout (tech/sky130.layers.json)
and the benchmark tree next to it, never through a path that exists on one machine only;
$HANAN_LAYERS_JSON and $SKY130_BENCH still override."""
import json
import os
import re
import subprocess
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
TABLE = os.path.join(REPO, "tech", "sky130.layers.json")
MACRO_DIR = os.path.join(REPO, "klayout", "pymacros")
# the macros that work the layer table out when they are loaded
AT_LOAD = ["hanan_complete_net.lym", "hanan_complete_all_nets.lym", "hanan_gen_pwr_grid.lym", "hanan_net_panel.lym"]
ALL = AT_LOAD + ["hanan_net_context_menu.lym"]
sys.path.insert(0, os.path.join(REPO, "bin"))


def body(macro):
    return re.search(r"<!\[CDATA\[(.*?)\]\]>", open(os.path.join(MACRO_DIR, macro)).read(), re.S).group(1)


def run(prog, env):
    env = dict({"PATH": "/usr/bin:/bin", "HOME": os.environ.get("HOME", "/")}, **env)
    r = subprocess.run([sys.executable, "-c", "import importlib, os, shutil, sys\n" + prog],
                       env=env, capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return r.stdout.strip()


def at_load(macro, env):
    code = body(macro)
    start = code.index("def _find_router")
    end = code.index("\n\n", code.index("LAYERS_JSON = os.environ"))
    return run(code[start:end] + "\nprint(LAYERS_JSON)", env)


def test_the_checkout_has_the_sky130_layer_table():
    table = json.load(open(TABLE))
    assert {e["Layer"] for e in table["Abstraction"]} >= {"li1", "M1", "M2", "M3", "M4", "M5"}


@pytest.mark.parametrize("macro", AT_LOAD)
def test_a_macro_takes_the_table_of_the_checkout_its_helpers_are_in(macro):
    assert at_load(macro, {"HANAN_ROUTER_DIR": REPO}) == TABLE


@pytest.mark.parametrize("macro", AT_LOAD)
def test_hanan_layers_json_overrides_the_table_of_the_checkout(macro):
    assert at_load(macro, {"HANAN_ROUTER_DIR": REPO, "HANAN_LAYERS_JSON": "/x/l.json"}) == "/x/l.json"


@pytest.mark.parametrize("macro", AT_LOAD)
def test_a_macro_that_finds_no_helpers_names_no_table(macro):
    assert at_load(macro, {}) == ""


def test_the_right_click_menu_resolves_the_table_the_same_way():
    code = body("hanan_net_context_menu.lym")
    block = code[code.index("def _router"):code.index("def _net_actions")] + "\nprint(_layers_json())"
    assert run(block, {"HANAN_ROUTER_DIR": REPO}) == TABLE
    assert run(block, {"HANAN_ROUTER_DIR": REPO, "HANAN_LAYERS_JSON": "/x/l.json"}) == "/x/l.json"
    assert run(block, {}) == ""


def test_the_em_width_table_reads_the_checkouts_layer_table():
    import em_width_lookup
    assert em_width_lookup.LAYERS_JSON == TABLE
    assert em_width_lookup.min_widths_um()["M1"] == 0.14


def test_the_benchmark_tree_is_looked_for_next_to_the_checkout():
    import bench_sky130
    assert bench_sky130.DEFAULT_BENCH == os.path.join(os.path.dirname(REPO), "sky130-benchmarks")


def tracked_text_files():
    out = subprocess.run(["git", "-C", REPO, "ls-files", "bin", "klayout", "test/*.py", "test/*.sh", "README.md"],
                         capture_output=True, text=True).stdout.split()
    return [f for f in out if f != "test/test_default_paths.py"]


def test_no_script_macro_or_test_names_a_home_or_scratch_folder():
    bad = []
    for f in tracked_text_files():
        try:
            text = open(os.path.join(REPO, f)).read()
        except (UnicodeDecodeError, FileNotFoundError):
            continue
        if re.search(r"/data1/|/home/[a-z]|/Users/", text):
            bad.append(f)
    assert bad == []
