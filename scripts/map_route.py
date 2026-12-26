#!/usr/bin/env python3
"""Drive the fixed mapping route using only the SLAM pose estimate, then save the map.

SLAM starts its map at the robot. The declared start pose (heading 0) is added to every estimate
and to the saved origin: a fixed translation known in advance, never fitted to simulator truth.

usage: map_route.py LAYOUT OUTPUT_PREFIX   (writes PREFIX.pgm and PREFIX.yaml)
"""
import math
import subprocess
import sys
import time
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.parameter import Parameter
from tf2_ros import Buffer, TransformException, TransformListener

# Each half is circled, then revisited after the crossing so that loop closure has work to do.
WEST = [(-3.2, 0.0), (-4.7, -2.2), (-3.0, -2.8), (-3.0, 0.0), (-4.7, 2.2), (-2.9, 2.4), (-3.0, 0.0)]
EAST = [(3.0, 0.0), (4.7, -2.2), (3.0, -2.6), (3.0, 0.0), (4.7, 2.4), (3.0, 2.3), (3.0, 0.0)]
ROUTES = {"aisle": WEST + EAST + [(-3.0, 0.0), (-4.0, 1.4)],
          "open": WEST + EAST + [(2.0, 3.2), (-2.0, 3.2), (-3.0, 0.0), (-2.0, -3.2), (2.0, -3.2),
                                 (3.0, 0.0), (-3.0, 0.0), (-4.0, 1.4)]}


def main():
    layout, prefix = sys.argv[1], Path(sys.argv[2])
    config = Path(__file__).resolve().parents[1] / "src/warehouse_description/config/layouts.yaml"
    start = yaml.safe_load(config.read_text())["layouts"][layout]["starts"]["r1"]
    if start[2] != 0.0:
        sys.exit("the mapping start heading must be 0 so that the offset is a pure translation")
    if prefix.with_suffix(".yaml").exists():
        sys.exit(f"refusing to overwrite {prefix}.yaml")
    rclpy.init()
    node = rclpy.create_node("map_route", parameter_overrides=[Parameter("use_sim_time", value=True)])
    tf = Buffer()
    TransformListener(tf, node)
    pub = node.create_publisher(Twist, "/r1/cmd_vel", 10)
    wall, travelled, previous = time.monotonic() + 280, 0.0, None

    def pose():
        t = tf.lookup_transform("map", "r1/base_link", rclpy.time.Time()).transform
        return start[0] + t.translation.x, start[1] + t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    def drive(v, w):
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(v), float(w)
        pub.publish(cmd)

    for goal in ROUTES[layout]:
        best, best_time = math.inf, time.monotonic()
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() > wall:
                drive(0, 0)
                sys.exit(f"FAIL: watchdog before reaching {goal}")
            try:
                x, y, a = pose()
            except TransformException:
                continue
            if previous:
                travelled += math.dist(previous, (x, y))
            previous = (x, y)
            distance = math.hypot(goal[0] - x, goal[1] - y)
            if distance < 0.12:
                print(f"reached {goal} at {travelled:.1f} m", flush=True)
                break
            error = math.atan2(goal[1] - y, goal[0] - x) - a
            error = math.atan2(math.sin(error), math.cos(error))
            if distance + 0.3 * abs(error) < best - 0.02:
                best, best_time = distance + 0.3 * abs(error), time.monotonic()
            if time.monotonic() > best_time + 20:
                drive(0, 0)
                sys.exit(f"FAIL: no progress to {goal} from ({x:.2f}, {y:.2f}, {a:.2f})")
            drive(0 if abs(error) > 0.35 else min(0.45, max(0.1, distance)),
                  max(-0.9, min(0.9, 1.8 * error)))
    for _ in range(20):
        drive(0, 0)
        rclpy.spin_once(node, timeout_sec=0.05)
    time.sleep(3)  # allow the last map update
    print(f"route complete: {len(ROUTES[layout])} waypoints, {travelled:.1f} m", flush=True)
    prefix.parent.mkdir(parents=True, exist_ok=True)
    run = subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(prefix),
                          "--ros-args", "-p", "use_sim_time:=true", "-p", "save_map_timeout:=10.0"],
                         capture_output=True, text=True, timeout=30)
    if run.returncode or not prefix.with_suffix(".yaml").exists():
        sys.exit("FAIL: map_saver_cli\n" + run.stdout + run.stderr)
    meta = yaml.safe_load(prefix.with_suffix(".yaml").read_text())
    meta["origin"] = [round(meta["origin"][0] + start[0], 4), round(meta["origin"][1] + start[1], 4), 0]
    meta["image"] = prefix.with_suffix(".pgm").name
    prefix.with_suffix(".yaml").write_text(
        f"# Origin shifted by the declared start pose {start[:2]} so that map = world frame.\n"
        + yaml.safe_dump(meta, sort_keys=False))


if __name__ == "__main__":
    main()
