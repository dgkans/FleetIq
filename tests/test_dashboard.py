import importlib.util
from pathlib import Path

import pytest
import yaml

pytest.importorskip("fastapi")
pytest.importorskip("httpx")
from fastapi.testclient import TestClient  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("dashboard", ROOT / "src/warehouse_tools/scripts/dashboard.py")
dash = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dash)
LAYOUT = yaml.safe_load((ROOT / "src/warehouse_description/config/layouts.yaml").read_text())["layouts"]["aisle"]
GOOD = {"job_id": "m-1", "pickup": "W1", "dropoff": "E1"}


class Fleet:
    def __init__(self):
        self.calls, self.answer = [], (0, "")

    def status(self):
        return {"robots": {}, "zone": {}}

    def events(self, after):
        return [{"n": n} for n in (1, 2, 3) if n > after]

    def mission(self, command, **fields):
        self.calls.append((command, fields))
        if self.answer is None:
            raise TimeoutError
        return self.answer


@pytest.fixture
def fleet():
    return Fleet()


@pytest.fixture
def web(fleet):
    return TestClient(dash.make_app(fleet, LAYOUT), base_url="http://127.0.0.1:8050")


def test_submit_repeat_and_cancel(web, fleet):
    assert web.post("/api/missions", json=GOOD).json() == {"result": "accepted"}
    fleet.answer = (1, "")
    assert web.post("/api/missions", json=GOOD).json() == {"result": "already known"}
    fleet.answer = (0, "")
    assert web.delete("/api/missions/m-1").status_code == 200
    assert [c for c, _ in fleet.calls] == ["submit", "submit", "cancel"]


@pytest.mark.parametrize("change", [{"pickup": "nowhere"}, {"pickup": "west_gate"}, {"dropoff": "W1"}, {"job_id": ""},
                                    {"job_id": "a b"}, {"deadline_s": -1}])
def test_invalid_missions_never_reach_the_fleet(web, fleet, change):
    assert web.post("/api/missions", json={**GOOD, **change}).status_code == 422
    assert fleet.calls == []


def test_refusal_and_silence_are_reported(web, fleet):
    fleet.answer = (2, "id is used")
    assert web.post("/api/missions", json=GOOD).status_code == 409
    fleet.answer = None
    assert web.post("/api/missions", json=GOOD).status_code == 503


def test_other_sites_are_refused(web, fleet):
    assert web.post("/api/missions", json=GOOD, headers={"origin": "http://evil.example"}).status_code == 403
    assert web.get("/api/status", headers={"host": "evil.example"}).status_code == 403
    assert web.post("/api/missions", json=GOOD, headers={"origin": "http://127.0.0.1:8050"}).status_code == 200
    assert len(fleet.calls) == 1


def test_event_paging_and_page(web):
    assert [e["n"] for e in web.get("/api/events?after=1").json()] == [2, 3]
    assert "FleetIQ" in web.get("/").text
