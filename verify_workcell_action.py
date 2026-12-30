#!/usr/bin/env python3
"""Verify feedback, mid-motion cancellation, and a fresh goal on the mock workcell."""

from contextlib import suppress
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from ur5e_workcell.action import RunWorkcell
import rclpy


STATUS = {
    GoalStatus.STATUS_ACCEPTED: "ACCEPTED",
    GoalStatus.STATUS_EXECUTING: "EXECUTING",
    GoalStatus.STATUS_CANCELING: "CANCELING",
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
}
STAGES = ["move_to_ready", "move_to_work", "return_to_ready"]


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


class Acceptance(Node):
    def __init__(self):
        super().__init__("workcell_action_acceptance")
        self.client = ActionClient(self, RunWorkcell, "/run_workcell")
        self.controller_goals = {}
        self.joints = []
        self.feedback = []
        self.create_subscription(
            GoalStatusArray,
            "/joint_trajectory_controller/follow_joint_trajectory/_action/status",
            self.controller_status,
            qos_profile_action_status_default,
        )
        self.create_subscription(JointState, "/joint_states", self.joint_state, qos_profile_sensor_data)

    def controller_status(self, message):
        for goal in message.status_list:
            identifier = bytes(goal.goal_info.goal_id.uuid).hex()
            if self.controller_goals.get(identifier) != goal.status:
                print(f"controller {identifier} {STATUS[goal.status]}", flush=True)
            self.controller_goals[identifier] = goal.status

    def joint_state(self, message):
        self.joints.append(dict(zip(message.name, message.position)))

    def on_feedback(self, message):
        feedback = message.feedback
        phase = (feedback.stage, feedback.phase)
        self.feedback.append(phase)
        print(f"feedback stage={phase[0]} phase={phase[1]}", flush=True)

    def until(self, condition, seconds, description):
        deadline = time.monotonic() + seconds
        while not condition():
            if time.monotonic() >= deadline:
                raise RuntimeError(f"Timed out waiting for {description}")
            rclpy.spin_once(self, timeout_sec=0.02)

    def result_of(self, future, seconds, description):
        self.until(future.done, seconds, description)
        return future.result()

    def observe(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.02)

    def run_case(self, name, cancel=False):
        print(f"CASE {name}", flush=True)
        self.feedback.clear()
        already_seen = set(self.controller_goals)
        handle = self.result_of(
            self.client.send_goal_async(RunWorkcell.Goal(), feedback_callback=self.on_feedback),
            5, "task acceptance",
        )
        require(handle.accepted, "Task goal was rejected")
        result = handle.get_result_async()
        if cancel:
            self.until(
                lambda: ("move_to_work", "executing") in self.feedback
                and any(identifier not in already_seen and status == GoalStatus.STATUS_EXECUTING
                        for identifier, status in self.controller_goals.items()),
                15, "work trajectory to start",
            )
            duplicate = self.result_of(
                self.client.send_goal_async(RunWorkcell.Goal()), 3, "concurrent request response"
            )
            require(not duplicate.accepted, "Concurrent goal was accepted")
            print("concurrent_goal=REJECTED", flush=True)
            self.observe(0.35)
            reply = self.result_of(handle.cancel_goal_async(), 3, "cancel response")
            require(
                len(reply.goals_canceling) == 1 and reply.goals_canceling[0].goal_id == handle.goal_id,
                "Task cancel was not accepted",
            )

        outcome = self.result_of(result, 30, "task terminal status")
        self.joints.clear()
        self.observe(0.30)
        controller = [status for identifier, status in self.controller_goals.items()
                      if identifier not in already_seen]
        print(f"task={STATUS[outcome.status]} stage={outcome.result.stage} "
              f"controllers={[STATUS[status] for status in controller]} message={outcome.result.message}", flush=True)
        if cancel:
            require(outcome.status == GoalStatus.STATUS_CANCELED, "Task was not canceled")
            require(outcome.result.stage == "move_to_work", "Unexpected cancel stage")
            require(controller == [GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED],
                    "Expected completed ready goal, canceled work goal and no return goal")
            require(not any(stage == "return_to_ready" for stage, _ in self.feedback), "Return phase was started")
            require(len(self.joints) > 10 and len(self.joints[0]) >= 6, "No post-cancel joint state samples")
            first = self.joints[0]
            max_delta = max(abs(sample[joint] - position)
                            for sample in self.joints for joint, position in first.items())
            require(max_delta <= 0.001, f"Joints moved after cancel: {max_delta} rad")
            print(f"post_cancel_joint_samples={len(self.joints)} max_delta_rad={max_delta:.6g}", flush=True)
        else:
            require(outcome.status == GoalStatus.STATUS_SUCCEEDED, "Task did not succeed")
            require(outcome.result.stage == "return_to_ready", "Missing return stage")
            require(controller == [GoalStatus.STATUS_SUCCEEDED] * 3, "Expected three successful controller goals")
            require([stage for stage, phase in self.feedback if phase == "executing"] == STAGES,
                    "Missing execution feedback")
        print(f"PASS {name}", flush=True)


def stop_server(server):
    for stop_signal, timeout in ((signal.SIGINT, 5), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
        if server.poll() is not None:
            return
        with suppress(ProcessLookupError):
            os.killpg(server.pid, stop_signal)
        try:
            server.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            continue
    raise RuntimeError("Workcell action server did not exit")


def main():
    command = sys.argv[1:]
    require(command, "Start the mock acceptance with bash ./复跑往返.sh verify-action")
    rclpy.init(args=[])
    node = Acceptance()
    server_log = Path(os.environ["ROS_LOG_DIR"]).parent / "action-server.log"
    try:
        with server_log.open("w", encoding="utf-8") as output, subprocess.Popen(
            command, stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
        ) as server:
            try:
                require(node.client.wait_for_server(timeout_sec=30), "Task action server was unavailable")
                node.run_case("cancel_while_moving", cancel=True)
                node.run_case("normal_after_cancel")
            finally:
                stop_server(server)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
