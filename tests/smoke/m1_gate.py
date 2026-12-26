#!/usr/bin/env python3
"""Milestone 1 gate: clock, TF, scan geometry, forward, turn and stop, checked against truth."""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Gate:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node(
            "m1_gate", parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.truth = self.scan = None
        self.contacts, self.contact_msgs = set(), 0
        self.node.create_subscription(Odometry, "/ground_truth/r1", self.on_truth, 10)
        self.node.create_subscription(LaserScan, "/r1/scan", self.on_scan, qos_profile_sensor_data)
        self.node.create_subscription(Contacts, "/r1/contacts", self.on_contacts, 10)
        self.pub = self.node.create_publisher(Twist, "/r1/cmd_vel", 10)
        self.tf = Buffer(cache_time=Duration(seconds=20))
        self.listener = TransformListener(self.tf, self.node)
        self.checks = {}

    def on_truth(self, m):
        self.truth = m

    def on_scan(self, m):
        self.scan = m

    def on_contacts(self, m):
        self.contact_msgs += 1
        self.contacts |= {c.collision2.name for c in m.contacts}

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def pose(self):
        p = self.truth.pose.pose
        return p.position.x, p.position.y, yaw(p.orientation)

    def spin(self, seconds, v=None, w=0.0):
        """Spin for simulated seconds, bounded by a wall-clock watchdog."""
        end, wall = self.now() + seconds, time.monotonic() + 10 + 5 * seconds
        while self.now() < end:
            if time.monotonic() > wall:
                raise TimeoutError("simulation stalled")
            if v is not None:
                cmd = Twist()
                cmd.linear.x, cmd.angular.z = v, w
                self.pub.publish(cmd)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def odom_pose(self):
        t = self.tf.lookup_transform("r1/odom", "r1/base_link", rclpy.time.Time()).transform
        return t.translation.x, t.translation.y, yaw(t.rotation)

    def check(self, name, ok, **values):
        self.checks[name] = {"ok": bool(ok), **{k: round(v, 4) if isinstance(v, float) else v
                                                for k, v in values.items()}}
        print(("PASS " if ok else "FAIL ") + name, self.checks[name])

    def run(self):
        wall = time.monotonic() + 40
        while not (self.truth and self.scan and self.tf.can_transform(
                "r1/odom", "r1/laser", rclpy.time.Time())):
            if time.monotonic() > wall:
                raise TimeoutError(f"startup: truth={bool(self.truth)} scan={bool(self.scan)}")
            rclpy.spin_once(self.node, timeout_sec=0.2)
        self.spin(2.0)
        x, y, a = self.pose()
        self.check("spawn_pose", math.hypot(x + 4.0, y - 1.4) < 0.03 and abs(a) < 0.03, x=x, y=y, yaw=a)

        s = self.scan
        self.check("scan_frame", s.header.frame_id == "r1/laser", frame=s.header.frame_id)
        self.spin(0.3)  # let the odometry pass the scan stamp
        self.tf.lookup_transform("r1/odom", "r1/laser", rclpy.time.Time.from_msg(s.header.stamp),
                                 Duration(seconds=1))
        # Heading +x at y = 1.4 the beam ahead meets the near face of block_north at x = -2.
        ahead = s.ranges[len(s.ranges) // 2]
        self.check("scan_range", abs(ahead - (-2.0 - (x + 0.20))) < 0.04, measured=ahead,
                   expected=-2.0 - (x + 0.20))
        # The left beam (+90 degrees) must hit the north side, proving the scan is not mirrored.
        left = s.ranges[round((math.pi / 2 - s.angle_min) / s.angle_increment)]
        self.check("scan_handedness", abs(left - (3.4 - y)) < 0.06, measured=left, expected=3.4 - y)

        ox, oy, oa = self.odom_pose()
        t0 = time.monotonic(), self.now()
        self.spin(3.0, 0.3)
        self.spin(1.0, 0.0)
        x1, y1, a1 = self.pose()
        ox1, _, _ = self.odom_pose()
        self.check("forward", 0.75 < x1 - x < 1.0 and abs(y1 - y) < 0.03, dx=x1 - x, dy=y1 - y)
        self.check("odometry_distance", abs((ox1 - ox) - (x1 - x)) < 0.03, odom=ox1 - ox, truth=x1 - x)
        self.spin(1.0, 0.0)
        x2, y2, _ = self.pose()
        self.check("stop", math.hypot(x2 - x1, y2 - y1) < 0.005, drift=math.hypot(x2 - x1, y2 - y1))
        _, _, oa1 = self.odom_pose()
        self.spin(3.0, 0.0, 0.5)
        self.spin(1.0, 0.0)
        a3 = self.pose()[2]
        oa3 = self.odom_pose()[2]
        self.check("turn_left_is_positive", 1.1 < wrap(a3 - a1) < 1.7, dyaw=wrap(a3 - a1))
        self.check("odometry_yaw", abs(wrap((oa3 - oa1) - (a3 - a1))) < 0.05,
                   odom=wrap(oa3 - oa1), truth=wrap(a3 - a1))
        rtf = (self.now() - t0[1]) / (time.monotonic() - t0[0])
        self.check("clock", rtf > 0.5, real_time_factor=rtf)
        self.check("no_contact_yet", self.contact_msgs == 0, messages=self.contact_msgs)
        # Prove that the contact stream works by touching the wall ahead on purpose.
        for _ in range(16):
            self.spin(1.0, 0.3)
            if self.contact_msgs:
                break
        self.spin(0.5, 0.0)
        self.check("contact_detected", self.contact_msgs > 0, touched=sorted(self.contacts))
        return all(c["ok"] for c in self.checks.values())


def main():
    gate = Gate()
    try:
        ok = gate.run()
    except Exception as error:  # report partial evidence, then fail
        print("FAIL exception:", repr(error))
        ok = False
    if len(sys.argv) > 1:
        with open(sys.argv[1], "x") as f:
            json.dump({"passed": ok, "checks": gate.checks}, f, indent=1)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
