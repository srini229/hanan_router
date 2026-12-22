"""The extraction and rip-up scripts take the PDK, the layer file and the router from the environment or
the command line, never from a path that exists on one machine only."""
import os
import sys

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(REPO, "bin"))

import pex


def test_pex_takes_the_pdk_from_pdk_root():
    assert pex.default_pdk({"PDK_ROOT": "/opt/pdks"}) == "/opt/pdks/sky130A"


def test_pex_without_pdk_root_falls_back_to_the_course_image_layout():
    assert pex.default_pdk({}) == "/cad/share/pdk/sky130A"


@pytest.fixture(scope="module")
def rr():
    for mod in ("gdstk", "klayout.db", "shapely"):
        pytest.importorskip(mod)
    import rip_and_reroute
    return rip_and_reroute


def test_rip_and_reroute_runs_the_router_of_its_own_checkout(rr):
    assert rr.default_router() == os.path.join(REPO, "hanan_router")


def test_rip_and_reroute_takes_the_layer_file_from_the_environment(rr):
    assert rr.default_layers({"HANAN_LAYERS_JSON": "/x/l.json", "SKY130_BENCH": "/b"}) == "/x/l.json"
    assert rr.default_layers({"SKY130_BENCH": "/b"}) == "/b/bench/primitives/lib/sky130.layers.json"
    assert rr.default_layers({}) is None


def test_rip_and_reroute_says_how_to_give_the_layer_file_when_there_is_none(rr, tmp_path):
    with pytest.raises(SystemExit) as e:
        rr.run(str(tmp_path / "none.gds"), str(tmp_path / "out"), layers=None)
    assert "HANAN_LAYERS_JSON" in str(e.value)


@pytest.mark.parametrize("script", ["pex.py", "mk_tb.py", "rip_and_reroute.py"])
def test_no_script_names_a_home_or_scratch_folder(script):
    text = open(os.path.join(REPO, "bin", script)).read()
    assert "/data1/" not in text and "/home/" not in text
