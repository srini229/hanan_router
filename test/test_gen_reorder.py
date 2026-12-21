"""The reorder smoke fixtures are what gen_reorder.py writes, so the generator and the files cannot drift apart."""
import os

import pytest

import gen_reorder

HERE = os.path.dirname(os.path.abspath(__file__))


@pytest.mark.parametrize("stem, nets, gap", [("reorder", 5, gen_reorder.REORDER_GAP),
                                             ("reorder_reroute", 6, gen_reorder.REORDER_REROUTE_GAP)])
def test_a_checked_in_fixture_is_what_the_generator_writes(tmp_path, stem, nets, gap):
    gen_reorder.write(str(tmp_path / stem), nets, gap)
    for suffix in (".netlist.json", "_ndr.json"):
        assert (tmp_path / (stem + suffix)).read_text() == open(os.path.join(HERE, stem + suffix)).read()


def test_the_left_pins_run_up_and_the_right_pins_down_so_every_pair_of_nets_crosses():
    netlist, _ndr = gen_reorder.fixture(5, (240, 580))
    y = {}
    for inst in netlist["modules"][0]["instances"]:
        y.setdefault(inst["fa_map"][0]["actual"], {})[inst["instance_name"][2]] = inst["transformation"]["oY"]
    nets = sorted(y)
    assert all((y[a]["L"] < y[b]["L"]) and (y[a]["R"] > y[b]["R"]) for a in nets for b in nets if a < b)


def test_the_wall_is_open_only_over_the_gap_on_every_routing_layer():
    netlist, ndr = gen_reorder.fixture(5, (240, 580))
    height = netlist["modules"][0]["bbox"][3]
    shapes = ndr[0]["obstacles"][0]["shapes"]
    assert sorted(shapes) == ["M1", "M2", "M3", "M4"]
    assert all(rects == [[670, 0, 730, 240], [670, 580, 730, height]] for rects in shapes.values())
