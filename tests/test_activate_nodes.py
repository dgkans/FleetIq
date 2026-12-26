"""The activator must survive lost replies and a failed transition, and must give up in the end."""
import importlib.util
from pathlib import Path

import pytest

pytest.importorskip("rclpy")
SPEC = importlib.util.spec_from_file_location("activate_nodes", Path(__file__).resolve().parents[1]
                                              / "src/warehouse_bringup/scripts/activate_nodes.py")
mod = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(mod)
UNCONFIGURED, INACTIVE, ACTIVE = 1, 2, 3


class Reply:
    def __init__(self, ready):
        self.ready = ready

    def done(self):
        return self.ready


class FakeNode:
    """`script` lists what happens to each request: ok, reply_lost, request_lost or fails."""

    def __init__(self, script=(), log=None):
        self.name, self.state, self.changes, self.script, self.log = "n", UNCONFIGURED, 0, list(script), log
        self.change, self.removed = self, 0

    def poll(self):
        return True

    def service_is_ready(self):
        return True

    def remove_pending_request(self, _):
        self.removed += 1

    def call_async(self, request):
        event = self.script.pop(0) if self.script else "ok"
        if event in ("ok", "reply_lost"):
            self.state = {1: INACTIVE, 3: ACTIVE}[request.transition.id]
            if self.log is not None:
                self.log.append((self.name, self.state))
        return Reply(event in ("ok", "fails"))


@pytest.fixture(autouse=True)
def clock(monkeypatch):
    now = [0.0]

    def tick():
        now[0] += 0.5
        return now[0]
    monkeypatch.setattr(mod.time, "monotonic", tick)


def finishes(nodes, steps=200):
    w = mod.work(nodes)
    return any(next(w, "done") == "done" for _ in range(steps))


@pytest.mark.parametrize("event", ["ok", "reply_lost", "request_lost", "fails"])
def test_recovers_at_either_step(event):
    for script in ([event], ["ok", event]):
        n = FakeNode(script)
        assert finishes([n]) and n.state == ACTIVE


def test_all_configured_before_any_is_activated():
    log = []
    a, b = FakeNode(log=log), FakeNode(["request_lost"], log)
    a.name, b.name = "a", "b"
    assert finishes([a, b])
    assert log == [("a", INACTIVE), ("b", INACTIVE), ("a", ACTIVE), ("b", ACTIVE)]


def test_never_reports_success_for_a_dead_node():
    assert not finishes([FakeNode(["fails"] * 1000)])
