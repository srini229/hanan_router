"""klayout/salt/make_grain.sh takes the layer file from its third argument or the environment, never from
a path that exists on one machine only."""
import os
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPT = os.path.join(os.path.dirname(HERE), "klayout", "salt", "make_grain.sh")


def _run(args, extra_env=None):
    env = {k: v for k, v in os.environ.items() if k not in ("HANAN_LAYERS_JSON", "SKY130_BENCH")}
    env.update(extra_env or {})
    return subprocess.run(["sh", SCRIPT] + args, env=env, capture_output=True, text=True)


def test_without_a_layer_file_it_stops_and_says_how_to_give_one(tmp_path):
    out = tmp_path / "grain"
    out.mkdir()
    (out / "keep.txt").write_text("x")
    r = _run([str(out)])
    assert r.returncode != 0
    assert "HANAN_LAYERS_JSON" in r.stderr
    assert (out / "keep.txt").exists()          # stopped before it cleared the output folder


def test_a_layer_file_that_is_not_there_is_named_before_anything_is_cleared(tmp_path):
    out = tmp_path / "grain"
    out.mkdir()
    (out / "keep.txt").write_text("x")
    r = _run([str(out), "0.1.0", str(tmp_path / "missing.json")])
    assert r.returncode != 0
    assert "missing.json" in r.stderr
    assert (out / "keep.txt").exists()


def test_the_script_names_no_home_or_scratch_folder():
    text = open(SCRIPT).read()
    assert "/data1/" not in text and "/home/" not in text
