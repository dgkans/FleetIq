#!/usr/bin/env python3
"""Check bridged /scan geometry against the wall in lidar_wall.sdf, plus /clock progress."""
import math
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan


def main():
    rclpy.init()
    node = rclpy.create_node("check_scan")
    scans, clocks = [], []
    node.create_subscription(LaserScan, "scan", scans.append, qos_profile_sensor_data)
    node.create_subscription(
        Clock, "clock", lambda m: clocks.append((time.monotonic(), m.clock.sec + m.clock.nanosec * 1e-9)),
        qos_profile_sensor_data)
    deadline = time.monotonic() + 25
    while len(scans) < 40 and time.monotonic() < deadline:  # warm-up: shaders, discovery
        rclpy.spin_once(node, timeout_sec=0.5)
    warm = len(clocks)
    while len(scans) < 100 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.5)
    if len(scans) < 100 or len(clocks) < warm + 2:
        sys.exit(f"FAIL: {len(scans)} scans, {len(clocks)} clock messages")
    scan, worst, hits, misses = scans[-1], 0.0, 0, 0
    for i, r in enumerate(scan.ranges):
        a = scan.angle_min + i * scan.angle_increment
        if abs(a) < math.atan2(1.9, 2.0):  # beam clearly on the 4 m wide wall
            hits += 1
            worst = max(worst, abs(r - 2.0 / math.cos(a)) if math.isfinite(r) else math.inf)
        elif abs(a) > math.atan2(2.1, 2.0) + 0.05:  # beam clearly past its edge
            misses += math.isfinite(r)
    stamps = [s.header.stamp.sec + s.header.stamp.nanosec * 1e-9 for s in scans]
    rate = (len(stamps) - 1) / (stamps[-1] - stamps[0])
    rtf = (clocks[-1][1] - clocks[warm][1]) / (clocks[-1][0] - clocks[warm][0])
    print(f"frame={scan.header.frame_id} centre={scan.ranges[len(scan.ranges) // 2]:.3f} m, "
          f"{hits} wall beams, worst error {worst:.4f} m, {misses} false returns, "
          f"{rate:.1f} Hz (sim time), RTF {rtf:.2f}")
    ok = worst < 0.03 and misses == 0 and 9 < rate < 11 and rtf > 0
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
