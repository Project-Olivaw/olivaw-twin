"""A robot's simulation runs that robot's own code, from its repo next to this one. Where a repo is missing, its
tests are skipped and say why. Where it is there and does not build, they fail: that is a finding."""

from collections.abc import Generator

import pytest

from olivaw_twin.sim.sitl import SitlMissing


@pytest.hookimpl(wrapper=True)
def pytest_runtest_call(item: pytest.Item) -> Generator[None, object, object]:
    try:
        return (yield)
    except SitlMissing as e:
        if " is not here: " not in str(e):
            raise
        pytest.skip(str(e).partition(": this simulation")[0])
