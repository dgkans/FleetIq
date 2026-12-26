"""The offline checker must accept a good log and catch each kind of corrupted one."""
import copy
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from check_events import check  # noqa: E402

ZONE = [-2, -0.45, 2, 0.45]


def e(t, source, kind, robot="", generation=0, ident="", detail=""):
    return dict(t=t, source=source, type=kind, robot=robot, generation=generation, id=ident, detail=detail)


GOOD = [e(0, "schedule", "plan", detail="v1 cost=9"), e(1, "agent", "leg_accepted", "r1", ident="v1/1"),
        e(1, "zone", "granted", "r1", 5), e(2, "zone", "entered", "r1", 5),
        e(4, "zone", "footprint_clear", "r1", 5), e(5, "zone", "released", "r1", 5),
        e(5, "zone", "granted", "r2", 6), e(6, "zone", "entered", "r2", 6),
        e(7, "schedule", "plan", detail="v2 cost=5"), e(8, "agent", "leg_accepted", "r1", ident="v2/2"),
        e(8, "zone", "footprint_clear", "r2", 6), e(9, "zone", "released", "r2", 6)]
TRACKS = {"r1": [(0, -4, 0, 0), (3, 0, 0, 0), (6, 4, 0, 0)], "r2": [(3, 4, 0, 0), (7, 0, 0, 0), (9, -4, 0, 0)]}


def test_good_log_passes_in_any_order():
    assert check(GOOD, TRACKS, ZONE) == []
    assert check(GOOD[:5] + [GOOD[6], GOOD[5]] + GOOD[7:], TRACKS, ZONE) == []


@pytest.mark.parametrize("name,change", [
    ("two owners", lambda g: g.pop(5)),
    ("reused generation", lambda g: g[6].update(generation=5)),
    ("released while inside", lambda g: g.pop(4)),
    ("foreign entry", lambda g: g[3].update(robot="r2")),
    ("version went back", lambda g: g[8].update(detail="v1 cost=5")),
    ("stale leg", lambda g: g[9].update(id="v1/1"))])
def test_corrupted_logs_are_caught(name, change):
    log = copy.deepcopy(GOOD)
    change(log)
    assert check(log, TRACKS, ZONE), name


def test_truth_overrules_a_clean_log():
    assert check(GOOD, {**TRACKS, "r2": [(3, 0, 0, 0)]}, ZONE)
