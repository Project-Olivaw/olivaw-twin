"""The robot's own firmware as a child process: one JSON line in and one out per control tick.

A robot that has a host build of its control code (a crate called something-sitl in its own repo) is
simulated with that code, not with a copy of it:

    self.fw = Sitl("zancudo", "zancudo-sitl")
    answer = self.fw.ask({"t_ms": 20, ...})

The program is built from the repo next to this one, once per Python process. Cargo itself decides
whether anything has changed, so an edit of the firmware is picked up by the next run. The answer must
be one JSON object per line; an answer with the key `error` is raised here. A program that answers with
several lines is read with `send` and `receive`.
"""

from __future__ import annotations

import contextlib
import fcntl
import json
import shutil
import subprocess
import tempfile
import weakref
from collections.abc import Iterator
from functools import cache
from pathlib import Path
from typing import Any

REPOS = Path(__file__).resolve().parents[5]     # the folder that holds olivaw-twin and the robots' repos
JOBS = 4                                        # rustc processes at a time: the Mac has 16 GB


class SitlMissing(SystemExit):
    """The program cannot be built here. A SystemExit, so that a command says why and nothing else."""


@contextlib.contextmanager
def _alone(crate: str) -> Iterator[None]:
    """One process at a time builds or starts this program.

    On macOS cargo puts a new copy of the program in place at every build, changed or not, and the
    system kills a program (signal 9) that is started in that moment. Two tests at once are enough.
    """
    with (Path(tempfile.gettempdir()) / f"olivaw-twin-{crate}.lock").open("w") as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        yield


def available(repo: str, crate: str, workspace: str = "firmware") -> bool:
    """Whether `build` has what it needs. For a test that must be skipped where the robot's repo is not."""
    return (REPOS / repo / workspace / crate / "Cargo.toml").is_file() and shutil.which("cargo") is not None


@cache
def build(repo: str, crate: str, workspace: str = "firmware") -> Path:
    """The program of `<repo>/<workspace>/<crate>`, built if it has to be. Raises SitlMissing with what to do."""
    where = REPOS / repo / workspace
    if not (where / crate / "Cargo.toml").is_file():
        raise SitlMissing(f"{crate} is not here: this simulation runs the robot's own code, from {where / crate}. "
                          f"Clone the {repo} repo next to olivaw-twin.")
    if shutil.which("cargo") is None:
        raise SitlMissing(f"cargo is not installed, and {crate} has to be built from {where}. Install Rust from rustup.rs.")
    command = ["cargo", "build", "--release", "-j", str(JOBS), "-p", crate, "--message-format=json-render-diagnostics"]
    with _alone(crate):
        done = subprocess.run(command, cwd=where, capture_output=True, text=True)
    if done.returncode:
        raise SitlMissing(f"{crate} does not build (in {where}):\n{done.stderr[-3000:]}")
    for line in done.stdout.splitlines():
        made = json.loads(line) if line.startswith("{") else {}
        if made.get("executable") and made["target"]["name"] == crate:
            return Path(made["executable"])
    raise SitlMissing(f"{crate} built, but it is not a program: it needs a src/main.rs")


def _stop(proc: subprocess.Popen[str]) -> None:
    """The end of its input is what tells the program to finish."""
    for pipe in (proc.stdin, proc.stdout):
        if pipe:
            pipe.close()
    try:
        proc.wait(timeout=2)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


class Sitl:
    """One running copy of a robot's firmware. It ends with this object, or with `close`."""

    def __init__(self, repo: str, crate: str, workspace: str = "firmware", args: tuple[str, ...] = ()) -> None:
        self.crate = crate
        self._last: dict[str, Any] = {}
        program = str(build(repo, crate, workspace))
        with _alone(crate):
            self._proc = subprocess.Popen([program, *args], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        self.close = weakref.finalize(self, _stop, self._proc)

    def ask(self, message: dict[str, Any]) -> dict[str, Any]:
        """One control tick."""
        self.send(message)
        return self.receive()

    def send(self, message: dict[str, Any]) -> None:
        """One line in, without waiting for an answer."""
        assert self._proc.stdin is not None
        self._last = message
        with contextlib.suppress(BrokenPipeError, ValueError):      # `receive` says that it has ended
            self._proc.stdin.write(json.dumps(message) + "\n")
            self._proc.stdin.flush()

    def receive(self) -> dict[str, Any]:
        """The next line out."""
        assert self._proc.stdout is not None
        line = "" if self._proc.stdout.closed else self._proc.stdout.readline()
        if not line:
            raise RuntimeError(f"{self.crate} has ended (exit code {self._proc.poll()}); the last message was {self._last}")
        answer = json.loads(line)
        if "error" in answer:
            raise RuntimeError(f"{self.crate}: {answer['error']}, in answer to {self._last}")
        return answer
