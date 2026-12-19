"""Stack runner: start and stop one stack (nav or plan) as smabo-ros's screen asks.

Runs in the stack's container (docker-compose.yml: nav, plan), which stays up.
It watches /robot/state from core's robot_manager: while the stack is enabled
(started from the screen) it runs

    ros2 launch smabo_bringup <stack>.launch.py robot:=<the model the stack uses>
        limits:=<what the connected robot can do (robot_limits), when known>

as a child process, and stops it when the stack is stopped. A different model
restarts it (the URDF / SRDF and parameters are read when it starts); new limits do
not (it would stop a robot on its way): /robot/<stack>/limits says which are in use. The other
stack is not touched, so either or both run. Without robot_manager (core not up
yet) nothing starts.

Parameters:
  stack    nav | plan
  restart_s  (10.0) a stack that exits by itself is started again after this long.

Only the first start passes $SMABO_MAP on (nav: navigate on that map right away);
later starts wait for Start SLAM / Start Navigation.
"""

from __future__ import annotations

import json
import os
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from . import robot_config, robot_limits
from .child_process import start_group, stop_group


KEEP = "\0keep"   # robot_manager is switching the model: leave the stack as it is


REV = "\0rev"   # wanted()'s model + this + rev: a reload (same model) restarts it too


def wanted(state: dict, stack: str) -> str | None:
    """The model ``stack`` should run with, from /robot/state; None: stop it; KEEP.
    A new ``rev`` (robot_manager's reload: the model's files changed) is part of it."""
    if state.get("busy"):
        return KEEP
    st = state.get("stacks", {}).get(stack, {})
    if not st.get("enabled") or not st.get("robot"):
        return None
    return f"{st['robot']}{REV}{st['rev']}" if st.get("rev") else st["robot"]


def launch_args(stack: str, source: str, limits: dict | None = None) -> list[str]:
    return ["ros2", "launch", "smabo_bringup", f"{stack}.launch.py",
            f"robot:={source.split(REV)[0]}",
            *([f"limits:={robot_limits.dumps(limits)}"] if limits else [])]


def launch_env(environ: dict[str, str], first: bool) -> dict[str, str]:
    """The child's environment: SMABO_MAP (navigate on it right away) only the first time."""
    env = dict(environ)
    if not first:
        env.pop("SMABO_MAP", None)
    return env


# how long the first start waits for the robot's limits (smabo-app's /base, /joints)
LIMITS_WAIT_S = 5.0


class StackRunner(Node):
    def __init__(self) -> None:
        self._stack = self._stack_param()
        super().__init__(f"{self._stack}_runner")
        self.declare_parameter("stack", self._stack)
        self.declare_parameter("restart_s", 10.0)
        self._restart_s = float(self.get_parameter("restart_s").value)
        self._want: str | None = None
        self._proc = None
        self._limits: dict = {}            # the robot's, the part this stack uses
        self._limits_by: float | None = None   # until when the first start waits for them
        self._running: str | None = None   # the model the child runs with
        self._retry_at = 0.0
        self._first = True
        self._wake = threading.Event()
        self._stop = False
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._limits_pub = self.create_publisher(String, f"robot/{self._stack}/limits", latched)
        self.create_subscription(String, "robot/state", self._on_state, latched)
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        self.get_logger().info(f"{self._stack}: waiting for the robot model (/robot/state)")

    @staticmethod
    def _stack_param() -> str:
        # the node name depends on the stack, so read it before the node exists
        import sys
        for a in sys.argv:
            if a.startswith("stack:="):
                s = a.split(":=", 1)[1]
                if s in robot_config.STACKS:
                    return s
        raise SystemExit("stack_runner: pass --ros-args -p stack:=nav|plan")

    def _on_state(self, msg: String) -> None:
        try:
            state = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(state.get("limits"), dict):
            self._limits = robot_limits.for_stack(state["limits"], self._stack)
        want = wanted(state, self._stack)
        if want == KEEP:
            return
        if want != self._want:
            self._want = want
            self._wake.set()

    def _loop(self) -> None:
        while not self._stop:
            self._wake.wait(timeout=1.0)
            self._wake.clear()
            want, proc = self._want, self._proc
            exited = proc is not None and proc.poll() is not None
            if proc is not None and (want != self._running or exited):
                if exited:
                    self.get_logger().warning(
                        f"{self._stack} exited ({proc.returncode}); again in {self._restart_s:.0f} s")
                    self._retry_at = time.monotonic() + self._restart_s
                else:
                    self.get_logger().info(f"stopping {self._stack}")
                    self._retry_at = 0.0
                stop_group(proc)
                self._proc, self._running = None, None
            if want and self._proc is None and time.monotonic() >= self._retry_at:
                limits = self._limits
                if self._limits_by is None:
                    self._limits_by = time.monotonic() + LIMITS_WAIT_S
                if not limits and time.monotonic() < self._limits_by:
                    continue
                self.get_logger().info(f"starting {self._stack} with {want.split(REV)[0]}")
                self._proc = start_group(launch_args(self._stack, want, limits),
                                         launch_env(dict(os.environ), self._first))
                self._running, self._first = want, False
                self._limits_pub.publish(String(data=robot_limits.dumps(limits)))

    def shutdown(self) -> None:
        self._stop = True
        self._wake.set()
        self._thread.join(timeout=2.0)
        stop_group(self._proc)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = StackRunner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
