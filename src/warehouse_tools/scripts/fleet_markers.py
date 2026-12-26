#!/usr/bin/env python3
"""RViz markers: aisle bounds and state, stations, current holder, waiting order and goals."""
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
from warehouse_msgs.msg import FleetEvent, Heartbeat, ZoneState

COLORS = {"r1": (0.15, 0.49, 0.88), "r2": (0.96, 0.45, 0.19), "r3": (0.0, 0.72, 0.58)}


def rgba(c, a=1.0):
    return ColorRGBA(r=float(c[0]), g=float(c[1]), b=float(c[2]), a=float(a))


class Markers(Node):
    def __init__(self):
        super().__init__("fleet_markers")
        layout = self.declare_parameter("layout", "aisle").value
        share = Path(get_package_share_directory("warehouse_description"))
        data = yaml.safe_load((share / "config/layouts.yaml").read_text())["layouts"][layout]
        self.aisle, self.stations = data["aisle"], data["stations"]
        self.zone, self.goals, self.pose = None, {}, {}
        latched = QoSProfile(depth=200, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(ZoneState, "/zone/state", lambda m: setattr(self, "zone", m), 10)
        self.create_subscription(FleetEvent, "/fleet/events", self.on_event, latched)
        self.create_subscription(Heartbeat, "/fleet/heartbeats", lambda m: self.pose.update({m.robot: m}), 20)
        self.pub = self.create_publisher(MarkerArray, "/fleet/markers", 1)
        self.create_timer(0.2, self.publish)

    def on_event(self, m):
        if m.source == "agent":
            if m.type == "nav_goal" and m.detail in self.stations:
                self.goals[m.robot] = m.detail
            elif m.type in ("completed", "failed", "cancelled", "leg_done"):
                self.goals.pop(m.robot, None)

    def marker(self, ns, i, kind, x, y, z, scale, color, text=""):
        m = Marker()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action, m.text = ns, i, kind, Marker.ADD, text
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = map(float, scale)
        m.color = color
        m.lifetime.sec = 1
        return m

    def publish(self):
        out, ink = [], rgba((0.1, 0.1, 0.1))
        for i, (name, (x, y, _)) in enumerate(self.stations.items()):
            out.append(self.marker("stations", i, Marker.CYLINDER, x, y, 0.01, (0.16, 0.16, 0.02), rgba((0.5, 0.5, 0.5))))
            out.append(self.marker("station_names", i, Marker.TEXT_VIEW_FACING, x, y + 0.24, 0.1, (0, 0, 0.18), ink, name))
        if self.aisle and self.zone:
            a, z = self.aisle, self.zone
            color = (0.86, 0.24, 0.24) if z.blocked and not z.holder else COLORS.get(z.holder, (0.04, 0.67, 0.14))
            cx, cy = (a["min_x"] + a["max_x"]) / 2, (a["min_y"] + a["max_y"]) / 2
            out.append(self.marker("aisle", 0, Marker.CUBE, cx, cy, 0.0, (a["max_x"] - a["min_x"], a["max_y"] - a["min_y"], 0.01), rgba(color, 0.35)))
            state = f"holder: {z.holder or 'none'}" + (f"  BLOCKED: {z.block_reason}" if z.blocked else "")
            queue = "waiting: " + (", ".join(f"{i + 1}. {r}" for i, r in enumerate(z.queue)) or "nobody")
            out.append(self.marker("aisle_text", 0, Marker.TEXT_VIEW_FACING, cx, 4.75, 0.5, (0, 0, 0.26), ink, state))
            out.append(self.marker("aisle_text", 1, Marker.TEXT_VIEW_FACING, cx, 4.4, 0.5, (0, 0, 0.26), ink, queue))
        for i, r in enumerate(sorted(self.pose)):
            h, color = self.pose[r], COLORS.get(r, (0.4, 0.3, 0.9))
            out.append(self.marker("robots", i, Marker.TEXT_VIEW_FACING, h.x, h.y + 0.45, 0.6, (0, 0, 0.28), rgba(color), r))
            if r in self.goals:
                gx, gy, _ = self.stations[self.goals[r]]
                line = self.marker("goals", i, Marker.ARROW, 0, 0, 0, (0.03, 0.1, 0.12), rgba(color, 0.7))
                line.points = [Point(x=h.x, y=h.y, z=0.05), Point(x=float(gx), y=float(gy), z=0.05)]
                out.append(line)
        self.pub.publish(MarkerArray(markers=out))


if __name__ == "__main__":
    rclpy.init()
    try:
        rclpy.spin(Markers())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
