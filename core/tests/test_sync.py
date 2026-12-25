"""`twin sync`: the files a robot takes from its own repo, copied or printed by a program there."""

import sys

import pytest

from olivaw_twin import robots
from olivaw_twin.cli import main
from olivaw_twin.sim import params


@pytest.fixture
def one_robot(tmp_path, monkeypatch):
    """A robot whose repo has one file to copy and a program that prints another."""
    repo = tmp_path / "bot"
    repo.mkdir()
    (repo / "params.toml").write_text("a = 1")
    (repo / "model.txt").write_text("<mujoco/>")
    printer = robots.Printed("bot", (sys.executable, "-c", "print(open('model.txt').read(), end='')"))
    monkeypatch.setattr("olivaw_twin.cli.REPO", tmp_path / "olivaw-twin")
    monkeypatch.setattr(params, "ROBOTS", tmp_path / "copies")
    monkeypatch.setattr(robots, "SOURCES", {"bot": "bot/params.toml", "gone": "gone/params.toml"})
    monkeypatch.setattr(robots, "MORE", {"bot": {"model.xml": printer}})
    return repo


def test_a_change_in_the_robots_repo_is_noticed(one_robot, tmp_path, capsys):
    assert main(["sync", "--check"]) == 1           # nothing copied yet
    assert main(["sync"]) == 0
    assert (tmp_path / "copies" / "bot" / "model.xml").read_text() == "<mujoco/>"
    assert main(["sync", "--check"]) == 0
    (one_robot / "model.txt").write_text("<mujoco model='new'/>")
    capsys.readouterr()
    assert main(["sync", "--check"]) == 1
    said = capsys.readouterr().out
    assert [line.split()[1] for line in said.splitlines() if "STALE" in line] == ["model.xml"]
    assert "its repo is not here" in said


def test_a_generator_that_fails_is_not_a_copy(one_robot):
    (one_robot / "model.txt").unlink()
    with pytest.raises(ValueError, match="failed in bot"):
        robots.fetch(robots.MORE["bot"]["model.xml"], one_robot.parent)
