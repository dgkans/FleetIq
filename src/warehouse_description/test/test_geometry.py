"""Check that the layout means what the project claims, using the generated collision geometry."""
import math
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
CONFIG = yaml.safe_load((PKG / "config/layouts.yaml").read_text())
L, W = CONFIG["robot"]["length"], CONFIG["robot"]["width"]
RADIUS = math.hypot(L, W) / 2


def collision_boxes(layout):
    out = {}
    for model in ET.parse(PKG / f"worlds/{layout}.sdf").getroot().iter("model"):
        size = model.find("link/collision/geometry/box/size")
        if size is None:
            continue
        x, y = map(float, model.find("pose").text.split()[:2])
        sx, sy = map(float, size.text.split()[:2])
        out[model.get("name")] = (x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2)
    return out


def distance(box, x, y):
    return math.hypot(max(box[0] - x, 0, x - box[2]), max(box[1] - y, 0, y - box[3]))


def segment_distance(p, a, b):
    t = ((p[0] - a[0]) * (b[0] - a[0]) + (p[1] - a[1]) * (b[1] - a[1])) / math.dist(a, b) ** 2
    t = min(1, max(0, t))
    return math.dist(p, (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])))


def test_generated_files_are_current():
    subprocess.run([sys.executable, PKG / "scripts/generate_worlds.py", "--check"], check=True)


def test_aisle_fits_one_robot_but_not_two():
    boxes = collision_boxes("aisle")
    width = boxes["block_north"][1] - boxes["block_south"][3]
    aisle = CONFIG["layouts"]["aisle"]["aisle"]
    assert width == pytest.approx(aisle["max_y"] - aisle["min_y"])
    assert boxes["block_north"][0] == aisle["min_x"] and boxes["block_north"][2] == aisle["max_x"]
    assert 2 * RADIUS + 0.15 < width < 2 * W


def test_aisle_is_the_only_link():
    boxes = collision_boxes("aisle")
    assert boxes["block_north"][3] >= boxes["wall_north"][1]
    assert boxes["block_south"][1] <= boxes["wall_south"][3]


@pytest.mark.parametrize("layout", ["aisle", "open"])
def test_named_poses_have_turning_room(layout):
    boxes = collision_boxes(layout)
    data = CONFIG["layouts"][layout]
    for name, (x, y, _) in {**data["stations"], **data["starts"]}.items():
        clearance = min(distance(b, x, y) for b in boxes.values())
        assert clearance > RADIUS + 0.08, f"{layout}/{name}: {clearance:.2f} m"


def test_parked_robot_does_not_block_the_exit():
    s = CONFIG["layouts"]["aisle"]["stations"]
    for hold, gate, goals in (("west_hold", "west_gate", ("W1", "W2")),
                              ("east_hold", "east_gate", ("E1", "E2"))):
        for goal in goals:
            assert segment_distance(s[hold][:2], s[gate][:2], s[goal][:2]) > 2 * RADIUS + 0.3
        # The next robot can use the gate while the previous one stands at the exit pose.
        assert math.dist(s[gate][:2], s[gate.replace("gate", "exit")][:2]) > 2 * RADIUS + 0.3


def test_urdf_matches_declared_footprint():
    text = subprocess.run(["xacro", PKG / "urdf/robot.urdf.xacro", "robot:=r7"], check=True,
                          capture_output=True, text=True).stdout
    root = ET.fromstring(text)
    xs, ys = [], []
    for c in root.find("link[@name='r7/base_link']").findall("collision"):
        ox, oy, _ = map(float, c.find("origin").get("xyz").split())
        sx, sy, _ = map(float, c.find("geometry/box").get("size").split())
        xs += [ox - sx / 2, ox + sx / 2]
        ys += [oy - sy / 2, oy + sy / 2]
    assert (min(xs), max(xs)) == pytest.approx((-L / 2, L / 2))
    assert (min(ys), max(ys)) == pytest.approx((-W / 2, W / 2))
    assert all(link.get("name").startswith("r7/") for link in root.findall("link"))


def test_contact_sensor_references_real_collisions(tmp_path):
    urdf = tmp_path / "r7.urdf"
    subprocess.run(["xacro", PKG / "urdf/robot.urdf.xacro", "robot:=r7", "-o", urdf], check=True)
    sdf = subprocess.run(["gz", "sdf", "-p", urdf], check=True, capture_output=True, text=True).stdout
    link = ET.fromstring(sdf[sdf.index("<sdf"):]).find("model/link[@name='r7/base_link']")
    actual = {c.get("name") for c in link.findall("collision")}
    watched = {c.text for c in link.findall("sensor[@name='body_contact']/contact/collision")}
    assert watched and watched <= actual
    assert {n for n in actual if "caster" not in n} == watched
