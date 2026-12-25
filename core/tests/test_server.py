"""The viewer's server: what it says about a run."""

from olivaw_twin.log import RunWriter, read
from olivaw_twin.server import about


def test_about_says_what_each_signal_means(tmp_path):
    with RunWriter(tmp_path / "a.mcap", "potro", "sim") as w:
        w.declare("oven", {"t_in": "degC"})
        for i in range(3):
            w.write("est", i / 10, {"pitch": 0.1 * i})
            w.write("oven", i / 10, {"t_in": 20.0 + i})
    signals = {s["name"]: s for s in about(read(tmp_path / "a.mcap"), "a.mcap")["signals"]}
    assert "positive nose down" in signals["est.pitch"]["meaning"]
    assert signals["est.pitch"]["unit"] == "rad" and signals["est.pitch"]["n"] == 3
    assert signals["oven.t_in"]["meaning"] == ""        # not in the contract: nothing is made up
