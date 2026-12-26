import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("bench_report", ROOT / "scripts/bench_report.py")
br = importlib.util.module_from_spec(spec)
spec.loader.exec_module(br)


def path(*legs, dt=0.2):
    """legs: (seconds, speed along x)"""
    out, t, x = [], 0.0, 0.0
    for seconds, v in legs:
        for _ in range(round(seconds / dt)):
            out.append([t, x, 0.0, 0.0])
            t, x = t + dt, x + v * dt
    return out


@pytest.mark.parametrize("legs,count", [([(30, 0.3)], 0), ([(14, 0.0), (5, 0.4)], 0), ([(5, 0.4), (20, 0.0), (5, 0.4)], 1),
                                        ([(20, 0.0), (5, 0.4), (20, 0.0)], 2)])
def test_stall_definition(legs, count):
    p = path(*legs)
    assert len(br.stalls(p, [(0, 99, "arrived")], 200)) == count


def test_standing_without_a_goal_is_not_a_stall():
    assert br.stalls(path((60, 0.0)), [], 60) == []


def test_unresolved_only_if_nothing_followed():
    p = path((30, 0.0))
    assert br.stalls(p, [(0, 30, "failed")], 100)[0][2]
    assert not br.stalls(p, [(0, 30, "completed")], 100)[0][2]


def report(**over):
    ev = [dict(source="agent", robot="r1", t=t, type=k, detail="") for t, k in
          ((1, "waiting"), (6, "grant_received"), (90, "completed"))]
    base = dict(path_start=0, simulated_s=100.0, events=ev, completed_at_s={"a": 90.0}, samples=1000,
                contact_episodes=[{"t": 3, "pair": ["r1", "r2"]}, {"t": 4, "pair": ["crate", "r1"]}],
                paths={"r1": [], "r2": []}, dual_occupancy_samples=5, entries_without_grant=0, overlapping_grants=0,
                failed=[], min_centre_distance_m=1, distance_m={"r1": 1, "r2": 2}, real_time_factor=2, wall_s=50,
                peak_memory_mib=1, obstacle_log=[])
    return {**base, **over}


SCENARIO = dict(horizon_s=200, robots=["r1", "r2"], family="opposing", layout="aisle",
                jobs=[dict(id="a", release=10), dict(id="b", release=0)])


def test_unfinished_jobs_stay_in_the_denominator():
    m = br.metrics(report(), SCENARIO)
    assert (m["completed"], m["released"], m["finish_s"]) == (1, 2, None)
    assert m["throughput_per_h"] == 18 and m["median_latency_s"] == 80 and m["queue_wait_s"] == 5
    assert (m["robot_contacts"], m["other_contacts"], m["dual_occupancy_s"]) == (1, 1, 0.5)


def test_poor_instrumentation_makes_safety_counts_unavailable():
    for bad in (dict(samples=500), dict(contact_episodes="unavailable")):
        m = br.metrics(report(**bad), SCENARIO)
        assert m["robot_contacts"] is None and m["dual_occupancy_s"] is None


def test_a_navigation_retry_does_not_split_a_stall():
    kinds = ((0, "nav_goal"), (12, "nav_retry"), (12.1, "nav_goal"), (24, "failed"))
    r = report(events=[dict(source="agent", robot="r1", t=t, type=k, detail="") for t, k in kinds],
               paths={"r1": path((24, 0.0)), "r2": []}, simulated_s=30.0, samples=300)
    m = br.metrics(r, SCENARIO)
    assert (m["stalls"], m["unresolved_stalls"]) == (1, 1) and m["stall_s"] > 23
