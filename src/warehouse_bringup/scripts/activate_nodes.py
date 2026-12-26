#!/usr/bin/env python3
"""Configure and activate lifecycle nodes. usage: activate_nodes.py GROUP... with GROUP = /ns/a,/ns/b

Nav2's lifecycle manager sends each transition once and waits for the reply without a limit. A reply
lost during discovery then leaves the stack half started forever. Here the node's reported state
decides the next step, so a lost request or reply is only retried. Groups run side by side; inside a
group all nodes are configured in order, then all are activated in order. Exits 1 at the deadline.
"""
import sys
import time

import rclpy
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.utilities import remove_ros_args

DEADLINE, POLL, REPLY = 60.0, 0.1, 2.0  # wall seconds
STEPS = [(State.PRIMARY_STATE_UNCONFIGURED, Transition.TRANSITION_CONFIGURE),
         (State.PRIMARY_STATE_INACTIVE, Transition.TRANSITION_ACTIVATE)]


class Target:
    def __init__(self, node, name):
        self.name, self.state, self.asked, self.future, self.changes = name, None, 0.0, None, 0
        self.get = node.create_client(GetState, f"{name}/get_state")
        self.change = node.create_client(ChangeState, f"{name}/change_state")

    def poll(self):
        """Refresh the state; a reply that takes too long is dropped and asked for again."""
        now = time.monotonic()
        if self.future is not None and self.future.done():
            self.state, self.future = self.future.result().current_state.id, None
            return True
        if self.future is not None and now - self.asked > REPLY:
            self.get.remove_pending_request(self.future)
            self.future = None
        if self.future is None and now - self.asked > POLL and self.get.service_is_ready():
            self.future, self.asked = self.get.call_async(GetState.Request()), now
        return False


def work(targets):
    """Generator that finishes when every node of the group is active."""
    for need, transition in STEPS:
        for t in targets:
            pending = None
            while True:
                if not t.poll():
                    yield
                    continue
                if t.state not in (need, State.PRIMARY_STATE_UNCONFIGURED) and t.state in (
                        State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_ACTIVE):
                    break  # this step is done
                # A node still in `need` has either not received the request or failed it: ask again.
                if t.state == need and (pending is None or pending.done()
                                        or time.monotonic() - sent > REPLY) and t.change.service_is_ready():
                    if pending is not None and not pending.done():
                        t.change.remove_pending_request(pending)
                    request = ChangeState.Request()
                    request.transition.id = transition
                    pending, sent = t.change.call_async(request), time.monotonic()
                    t.changes += 1
                yield


def main():
    rclpy.init()
    node = rclpy.create_node("activate_nodes")
    groups = [[Target(node, n) for n in g.split(",")] for g in remove_ros_args(sys.argv)[1:]]
    running, start = [work(g) for g in groups], time.monotonic()
    while running and time.monotonic() - start < DEADLINE:
        running = [w for w in running if next(w, "done") != "done"]
        rclpy.spin_once(node, timeout_sec=0.02)
    retried = {t.name: t.changes for g in groups for t in g if t.changes > 2}
    if running:
        states = {t.name: t.state for g in groups for t in g if t.state != State.PRIMARY_STATE_ACTIVE}
        node.get_logger().fatal(f"startup failed after {DEADLINE:.0f} s, not active: {states}")
        return 1
    node.get_logger().info(f"all nodes active after {time.monotonic() - start:.1f} s, retried: {retried or 'none'}")
    return 0


if __name__ == "__main__":
    try:
        code = main()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        code = 0
    sys.exit(code)
