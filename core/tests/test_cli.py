"""The commands as a person types them, and the sweep behind two of them."""

import numpy as np
import pytest

from olivaw_twin import cli, sweep
from olivaw_twin.log import read
from olivaw_twin.sim import LIBRARY, params


@pytest.fixture(autouse=True)
def runs(tmp_path, monkeypatch):
    monkeypatch.setattr(cli, "RUNS", tmp_path / "runs")
    yield tmp_path / "runs"
    params._load.cache_clear()


def test_a_run_from_start_to_table(runs, capsys):
    strong = ["--set", "drive_efficiency=0.8", "--seconds", "3"]
    assert cli.main(["sim", "potro", *strong, "--note", "first"]) == 0
    assert cli.main(["info", "last"]) == 0
    out = capsys.readouterr().out
    assert "not measured yet" in out and "note: first" in out and "crank" in out
    first = cli._run("last")
    # the twin of a run made with the same numbers is the same run
    assert cli.main(["twin", str(first), "--set", "drive_efficiency=0.8"]) == 0
    a, b = read(first), read(cli._run("last"))
    assert np.interp(2.5, *a.get("truth.x")) == pytest.approx(np.interp(2.5, *b.get("truth.x")), abs=0.01)
    assert cli.main(["convert", str(first), "--hz", "20"]) == 0
    table = first.with_suffix(".csv").read_text().splitlines()
    assert "truth.x" in table[0] and len(table) == pytest.approx(61, abs=2)


def test_mistakes_are_said_in_a_sentence(capsys):
    assert cli.main(["sim", "potro", "--set", "nonsense=1", "--seconds", "1"]) == 2
    assert "no parameter nonsense" in capsys.readouterr().err
    with pytest.raises(SystemExit, match="no scenario moon"):
        cli.main(["sim", "potro", "--scenario", "moon"])
    with pytest.raises(SystemExit, match="no runs yet"):
        cli.main(["info", "last"])


def test_a_number_fitted_to_a_simulation_is_never_written(runs, capsys):
    cli.main(["sim", "potro", "--set", "drive_efficiency=0.8", "--seconds", "2"])
    with pytest.raises(SystemExit, match="says nothing about the robot"):
        cli.main(["fit", "last", "--numbers", "drive_efficiency", "--signals", "crank.speed", "--generations", "1", "--write"])


def test_fitted_numbers_go_into_the_file_with_their_history(tmp_path, monkeypatch):
    for f in ("hardware.toml", "sim.toml"):
        (tmp_path / "potro").mkdir(exist_ok=True)
        (tmp_path / "potro" / f).write_text((params.ROBOTS / "potro" / f).read_text())
    monkeypatch.setattr(params, "ROBOTS", tmp_path)
    before = params.Params.load("potro")
    cli.write_back("potro", {"foot_friction": 0.43219}, "walk-1.mcap")
    after = params.Params.load("potro")
    entry = after.table["foot_friction"]
    assert (entry.value, entry.status) == (0.4322, "fitted")
    assert "walk-1.mcap" in entry.source and before.table["foot_friction"].source[:20] in entry.source
    assert entry.range == before.table["foot_friction"].range
    assert [k for k in before.table if before.table[k] != after.table[k]] == ["foot_friction"]


def test_the_sweep_covers_what_is_unknown_and_picks_the_better_value():
    robots = sweep.draws("potro", 8, seed=1)
    lo, hi = params.Params.load("potro").tunable()["foot_friction"]
    seen = sorted(r["foot_friction"] for r in robots)
    for i, v in enumerate(seen):            # one robot in each eighth of the range
        assert lo + (hi - lo) * i / 8 <= v <= lo + (hi - lo) * (i + 1) / 8
    rows = sweep.choose("potro", LIBRARY["flat"].with_(seconds=3.0), "motor_stall_nm", [0.03, 0.12], "speed_m_s", robots=6)
    speed = {round(c.value, 3): c.middle["speed_m_s"] for c in rows}
    assert speed[0.12] > speed[0.03]
