from pathlib import Path

import pytest

from planner_bench.robot import load_robot

DATA = Path(__file__).parent / "data"


@pytest.fixture
def two_link():
    return load_robot(DATA / "two_link.urdf", DATA / "two_link.srdf")
