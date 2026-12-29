import json
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from controller_manager_msgs.srv import ListControllers
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from sensor_msgs.msg import JointState


JOINTS = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)
CONTROLLER = "joint_trajectory_controller"
TRAJECTORY_ACTION = f"/{CONTROLLER}/follow_joint_trajectory"
TOLERANCE_RAD = 0.01


def wait_for(node, condition, description, timeout=20.0):
    deadline = time.monotonic() + timeout
    while not condition():
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Timed out waiting for {description}")
        rclpy.spin_once(node, timeout_sec=0.1)


def send_goal(node, client, goal, action):
    if not client.wait_for_server(timeout_sec=20.0):
        raise RuntimeError(f"Action server unavailable: {action}")
    response = client.send_goal_async(goal)
    wait_for(node, response.done, f"{action} goal response")
    handle = response.result()
    if not handle.accepted:
        raise RuntimeError(f"Goal rejected: {action}")
    result = handle.get_result_async()
    wait_for(node, result.done, f"{action} result")
    outcome = result.result()
    code = outcome.result.error_code.val
    if outcome.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
        raise RuntimeError(f"{action}: action status={outcome.status}, MoveIt error_code={code}")
    return outcome.result


def check_controller_states(node):
    client = node.create_client(ListControllers, "/controller_manager/list_controllers")
    if not client.wait_for_service(timeout_sec=20.0):
        raise RuntimeError("Controller manager service unavailable")
    deadline = time.monotonic() + 20.0
    required = ("joint_state_broadcaster", CONTROLLER)
    while True:
        future = client.call_async(ListControllers.Request())
        wait_for(node, future.done, "controller state response", timeout=4.0)
        states = {entry.name: entry.state for entry in future.result().controller}
        if all(states.get(name) == "active" for name in required):
            return {name: states[name] for name in required}
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Required controllers never became active: {states}")
        time.sleep(0.2)


def verify(node):
    joints = None
    controller_goals = {}

    def on_joint_state(message):
        nonlocal joints
        positions = dict(zip(message.name, message.position))
        if all(name in positions for name in JOINTS):
            joints = {
                "stamp_ns": message.header.stamp.sec * 10**9 + message.header.stamp.nanosec,
                "positions_rad": {name: positions[name] for name in JOINTS},
            }

    def on_controller_status(message):
        for goal in message.status_list:
            controller_goals[bytes(goal.goal_info.goal_id.uuid).hex()] = goal.status

    node.create_subscription(JointState, "/joint_states", on_joint_state, qos_profile_sensor_data)
    node.create_subscription(
        GoalStatusArray, f"{TRAJECTORY_ACTION}/_action/status", on_controller_status,
        qos_profile_action_status_default,
    )
    planner = ActionClient(node, MoveGroup, "/move_action")
    executor = ActionClient(node, ExecuteTrajectory, "/execute_trajectory")

    states = check_controller_states(node)
    wait_for(node, lambda: joints is not None, "six joints on /joint_states")
    before = joints
    target = before["positions_rad"].copy()
    target["shoulder_pan_joint"] += 0.25

    plan = MoveGroup.Goal()
    plan.request.group_name = "ur_manipulator"
    plan.request.start_state.is_diff = True
    plan.request.num_planning_attempts = 3
    plan.request.allowed_planning_time = 5.0
    plan.request.max_velocity_scaling_factor = 0.2
    plan.request.max_acceleration_scaling_factor = 0.2
    plan.request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=name, position=position, tolerance_above=0.001,
                        tolerance_below=0.001, weight=1.0)
        for name, position in target.items()
    ])]
    plan.planning_options.plan_only = True
    plan.planning_options.planning_scene_diff.is_diff = True
    plan.planning_options.planning_scene_diff.robot_state.is_diff = True
    planned = send_goal(node, planner, plan, "/move_action")
    trajectory = planned.planned_trajectory.joint_trajectory
    if len(trajectory.points) < 2 or set(trajectory.joint_names) != set(JOINTS):
        raise RuntimeError("Expected a multi-point trajectory with all six joints")
    end = trajectory.points[-1]
    planned_end = dict(zip(trajectory.joint_names, end.positions))

    # Send the exact trajectory returned by the planner.
    executed = send_goal(node, executor, ExecuteTrajectory.Goal(
        trajectory=planned.planned_trajectory,
    ), "/execute_trajectory")
    result_stamp = node.get_clock().now().nanoseconds
    wait_for(node, lambda: joints["stamp_ns"] > result_stamp, "joint state after execution")
    after = joints
    wait_for(node, lambda: GoalStatus.STATUS_SUCCEEDED in controller_goals.values(),
             "FollowJointTrajectory SUCCEEDED")

    error = max(abs(after["positions_rad"][name] - target[name]) for name in JOINTS)
    if error > TOLERANCE_RAD:
        raise RuntimeError(f"Final joint error {error:.6f} rad exceeds {TOLERANCE_RAD} rad")
    return {
        "robot": "UR5e",
        "planning_group": plan.request.group_name,
        "controllers": states,
        "moveit_plan_code": planned.error_code.val,
        "moveit_execute_code": executed.error_code.val,
        "trajectory_action": TRAJECTORY_ACTION,
        "trajectory_action_status": controller_goals,
        "trajectory_points": len(trajectory.points),
        "trajectory_duration_s": end.time_from_start.sec + end.time_from_start.nanosec / 10**9,
        "joint_states_before": before,
        "target_positions_rad": target,
        "planned_end_positions_rad": planned_end,
        "joint_states_after": after,
        "max_abs_target_error_rad": error,
    }


def main():
    rclpy.init()
    node = rclpy.create_node("ur5e_baseline_check")
    try:
        print(json.dumps(verify(node), indent=2))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
