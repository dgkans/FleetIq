"""Shared helpers for navigation gates. Truth is used here for judging, never for driving."""
import math
import subprocess
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import BehaviorTreeLog
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from ros_gz_interfaces.msg import Contacts
from tf2_ros import Buffer, TransformException, TransformListener

STATUS = {GoalStatus.STATUS_SUCCEEDED: "succeeded", GoalStatus.STATUS_ABORTED: "aborted",
          GoalStatus.STATUS_CANCELED: "canceled"}


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Robot:
    def __init__(self, node, tf, name):
        self.node, self.tf, self.name = node, tf, name
        self.truth, self.errors, self.contacts, self.bt = None, [], set(), []
        self.pending = []
        node.create_subscription(Odometry, f"/ground_truth/{name}", self.on_truth, 50)
        node.create_subscription(Contacts, f"/{name}/contacts", self.on_contacts, 10)
        node.create_subscription(BehaviorTreeLog, f"/{name}/behavior_tree_log", self.on_bt, 50)
        self.client = ActionClient(node, NavigateToPose, f"/{name}/navigate_to_pose")

    def on_contacts(self, m):
        self.contacts |= {c.collision2.name for c in m.contacts}

    def on_bt(self, m):
        self.bt += [(e.timestamp.sec + e.timestamp.nanosec * 1e-9, e.node_name, e.current_status)
                    for e in m.event_log if e.current_status in ("RUNNING", "FAILURE", "SUCCESS")]

    def on_truth(self, m):
        self.truth = m
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if not self.pending or stamp - self.pending[-1][0] >= 0.2:
            self.pending.append((stamp, m))
        # Compare at the truth stamp once the localization has caught up with it.
        while self.pending and stamp - self.pending[0][0] > 0.5:
            t, old = self.pending.pop(0)
            try:
                est = self.tf.lookup_transform("map", f"{self.name}/base_link",
                                               rclpy.time.Time.from_msg(old.header.stamp)).transform
            except TransformException:
                continue
            p = old.pose.pose
            self.errors.append((t, math.hypot(est.translation.x - p.position.x,
                                              est.translation.y - p.position.y),
                                abs(wrap(yaw(est.rotation) - yaw(p.orientation)))))

    def true_pose(self):
        p = self.truth.pose.pose
        return p.position.x, p.position.y, yaw(p.orientation)

    def rmse(self, since=0.0):
        e = [x for x in self.errors if x[0] >= since]
        if not e:
            return None
        return {"samples": len(e), "translation_m": round(math.sqrt(sum(x[1] ** 2 for x in e) / len(e)), 4),
                "max_translation_m": round(max(x[1] for x in e), 4),
                "yaw_rad": round(math.sqrt(sum(x[2] ** 2 for x in e) / len(e)), 4)}


class Session:
    def __init__(self, robots=("r1",)):
        rclpy.init()
        self.node = rclpy.create_node("gate", parameter_overrides=[
            Parameter("use_sim_time", value=True)])
        self.tf = Buffer(cache_time=Duration(seconds=20))
        self.listener = TransformListener(self.tf, self.node)
        self.robots = {r: Robot(self.node, self.tf, r) for r in robots}
        self.checks = {}

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def spin_until(self, done, wall, what):
        end = time.monotonic() + wall
        while not done():
            if time.monotonic() > end:
                raise TimeoutError(what)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def sleep(self, seconds):
        end = self.now() + seconds
        self.spin_until(lambda: self.now() >= end, 20 + 5 * seconds, "simulation stalled")

    def wait_ready(self, wall=60):
        for r in self.robots.values():
            self.spin_until(lambda r=r: r.truth is not None and r.client.server_is_ready()
                            and self.tf.can_transform("map", f"{r.name}/base_link", rclpy.time.Time()),
                            wall, f"{r.name} not ready")
        self.sleep(1.0)

    def send(self, robot, x, y, a):
        """Retry until the lifecycle node accepts goals; returns the goal handle."""
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        for _ in range(20):
            future = self.robots[robot].client.send_goal_async(goal)
            self.spin_until(future.done, 10, "no goal response")
            if future.result().accepted:
                return future.result()
            self.sleep(0.5)
        raise RuntimeError("goal rejected")

    def finish(self, handle, wall=120, each=None):
        future = handle.get_result_async()

        def done():
            if each:
                each()
            return future.done()
        self.spin_until(done, wall, "navigation did not terminate")
        response = future.result()
        return STATUS.get(response.status, str(response.status)), response.result.error_code

    def check(self, name, ok, **values):
        self.checks[name] = {"ok": bool(ok), **values}
        print("PASS" if ok else "FAIL", name, values, flush=True)

    @staticmethod
    def gz_service(service, request_type, request):
        run = subprocess.run(["gz", "service", "-s", service, "--reqtype", request_type, "--reptype",
                              "gz.msgs.Boolean", "--timeout", "3000", "--req", request],
                             capture_output=True, text=True, timeout=10)
        if "true" not in run.stdout:
            raise RuntimeError(f"{service}: {run.stdout} {run.stderr}")

    def add_box(self, name, x, y, sx, sy):
        g = f"<geometry><box><size>{sx} {sy} 0.5</size></box></geometry>"
        sdf = (f"<sdf version='1.10'><model name='{name}'><static>true</static><link name='link'>"
               f"<collision name='c'>{g}</collision><visual name='v'>{g}</visual></link></model></sdf>")
        self.gz_service("/world/warehouse/create", "gz.msgs.EntityFactory",
                        f'sdf: "{sdf}", pose: {{position: {{x: {x}, y: {y}, z: 0.25}}}}')

    def remove(self, name):
        self.gz_service("/world/warehouse/remove", "gz.msgs.Entity", f'name: "{name}", type: MODEL')
