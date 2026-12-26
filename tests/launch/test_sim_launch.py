"""Launch smoke test: one simulated robot comes up, its clock runs, it moves on command and it stops.

Run with: python3 -m pytest tests/launch   (needs a built and sourced workspace, about 20 s)
"""
import os
import signal
import subprocess
import time

import pytest

pytest.importorskip("warehouse_msgs")
import rclpy  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402


@pytest.fixture
def simulation(tmp_path):
    os.environ.update(ROS_DOMAIN_ID="58", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", GZ_PARTITION=f"smoke_{os.getpid()}")
    with open(tmp_path / "launch.log", "w") as log:
        p = subprocess.Popen(["ros2", "launch", "warehouse_bringup", "sim.launch.py", "speed:=2.0"], stdout=log,
                             stderr=subprocess.STDOUT, start_new_session=True)
        rclpy.init()
        yield rclpy.create_node("smoke")
        rclpy.shutdown()
        p.send_signal(signal.SIGINT)
        try:
            p.wait(25)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
            pytest.fail("launch did not stop")


def wait(node, done, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end and not done():
        rclpy.spin_once(node, timeout_sec=0.1)
    return done()


def test_robot_moves_and_stops(simulation):
    node, odom, scans = simulation, [], []
    node.create_subscription(Odometry, "/r1/wheel_odom", odom.append, 10)
    node.create_subscription(LaserScan, "/r1/scan", scans.append, 10)
    drive = node.create_publisher(Twist, "/r1/cmd_vel", 1)
    assert wait(node, lambda: odom and scans, 40), "no odometry or scans"
    assert any(scans[-1].range_min < r < scans[-1].range_max for r in scans[-1].ranges)
    first, go = odom[-1], Twist()
    go.linear.x = 0.3

    def moved():
        drive.publish(go)
        return odom[-1].pose.pose.position.x - first.pose.pose.position.x > 0.3
    assert wait(node, moved, 20), "did not move"
    assert odom[-1].header.stamp.sec >= first.header.stamp.sec, "clock went backwards"

    def stopped():
        drive.publish(Twist())
        return abs(odom[-1].twist.twist.linear.x) < 0.01
    assert wait(node, stopped, 10), "did not stop"
