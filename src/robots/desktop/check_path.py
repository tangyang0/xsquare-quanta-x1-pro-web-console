"""Validate the replay against the measured robot configuration in MoveIt."""

import json
import math
import re
import sys
import time

from moveit_msgs.srv import GetStateValidity
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState


def check(node, request_data, client=None):
    states = []
    subscription = node.create_subscription(
        JointState, "/joint_states", states.append, qos_profile_sensor_data
    )
    deadline = time.monotonic() + 3
    while not states and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(subscription)
    if not states:
        raise RuntimeError("No joint feedback for path validation")
    msg = states[-1]
    measured = dict(zip(msg.name, msg.position, strict=True))
    age = time.time() - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9
    if (
        len(measured) != len(msg.name)
        or not all(map(math.isfinite, measured.values()))
        or not -0.1 <= age < 0.2
    ):
        raise RuntimeError("Stale or invalid joint feedback")
    right = request_data["arms"]["right"]["joint_names"]
    left = request_data["arms"]["left"]["joint_names"]
    for names, side in ((right, "right"), (left, "left")):
        planned = request_data[f"{side}_start"]
        if any(
            name not in measured or abs(measured[name] - expected) > 0.008
            for name, expected in zip(names, planned)
        ):
            raise RuntimeError(
                f"{side.capitalize()} arm changed during path validation"
            )

    endpoint = request_data.get("endpoint", "/check_state_validity")
    if endpoint != "/check_state_validity" and not re.fullmatch(
        r"/quanta_desktop/workcell_[0-9a-f]{16}/check_state_validity", endpoint
    ):
        raise ValueError("Unknown state validator")
    batch_size = 6 if client is not None else 1
    queries = []
    if client is None:
        client = node.create_client(GetStateValidity, endpoint)
    if not client.wait_for_service(timeout_sec=3):
        raise RuntimeError("MoveIt state validation is unavailable")
    request = GetStateValidity.Request()
    request.group_name = ""
    request.robot_state.joint_state.name = list(measured)
    positions = request_data["positions"]
    grips = request_data.get("grips")
    if not positions or (grips is not None and len(grips) != len(positions)):
        raise ValueError("Invalid path samples")
    for index, target in enumerate(positions):
        if len(target) != 12 or not all(map(math.isfinite, target)):
            raise ValueError("Invalid path target")
        state = measured | dict(zip(left + right, target, strict=True))
        if grips is not None:
            for key, v in zip(
                ("left_arm_gripper", "right_arm_gripper"), grips[index], strict=True
            ):
                if key not in measured or not math.isfinite(v):
                    raise ValueError("Invalid gripper state")
                if index == 0 and abs(v - measured[key]) > 0.008:
                    raise RuntimeError("Gripper changed before planning")
                state[key] = v
        request.robot_state.joint_state.position = list(state.values())
        queries.append((index, client.call_async(request)))
        if len(queries) == batch_size or index == len(positions) - 1:
            for sample, pending in queries:
                if not pending.done():
                    rclpy.spin_until_future_complete(node, pending, timeout_sec=2)
                if not pending.done():
                    raise RuntimeError(f"MoveIt timed out at sample {sample}")
                result = pending.result()
                if not result.valid:
                    contacts = [
                        (c.contact_body_1, c.contact_body_2) for c in result.contacts
                    ]
                    raise RuntimeError(
                        f"Invalid robot state at sample {sample}: {contacts}"
                    )
            queries.clear()
    return len(positions)


def worker(endpoint):
    from controller_manager_msgs.srv import ListControllers

    rclpy.init()
    node = rclpy.create_node("desktop_console_checks")
    ctrl = node.create_client(ListControllers, "/controller_manager/list_controllers")
    valid = node.create_client(GetStateValidity, endpoint)
    try:
        for line in sys.stdin:
            data = json.loads(line)
            try:
                if data["kind"] == "controllers":
                    if not ctrl.wait_for_service(timeout_sec=3):
                        raise RuntimeError("控制器服务不可用")
                    future = ctrl.call_async(ListControllers.Request())
                    rclpy.spin_until_future_complete(node, future, timeout_sec=3)
                    if not future.done():
                        raise TimeoutError("控制器查询超时")
                    result = [
                        c.name
                        for c in future.result().controller
                        if c.state == "active"
                    ]
                elif data["kind"] == "path" and data["endpoint"] == endpoint:
                    result = check(node, data, valid)
                else:
                    raise ValueError("检查请求无效")
                reply = dict(result=result)
            except Exception as exc:
                reply = dict(error=str(exc))
            print(json.dumps(dict(reply, seq=data["seq"])), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--worker":
        worker(sys.argv[2])
        sys.exit(0)
    data = json.load(sys.stdin)
    rclpy.init()
    node = rclpy.create_node("tare_replay_preflight")
    try:
        print(
            "Path checked with current joint feedback:",
            check(node, data),
            "samples",
            flush=True,
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()
