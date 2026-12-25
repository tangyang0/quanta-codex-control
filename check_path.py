"""Validate the replay against the measured robot configuration in MoveIt."""

import json
import math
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

    if client is None:
        client = node.create_client(GetStateValidity, request_data.get("service", "/check_state_validity"))
    if not client.wait_for_service(timeout_sec=3):
        raise RuntimeError("MoveIt state validation is unavailable")
    request = GetStateValidity.Request()
    request.group_name = ""
    request.robot_state.joint_state.name = list(measured)
    positions = request_data["positions"]
    for index, target in enumerate(positions):
        if len(target) != 12 or not all(map(math.isfinite, target)):
            raise ValueError("Invalid path target")
        state = measured | dict(zip(left + right, target, strict=True))
        request.robot_state.joint_state.position = list(state.values())
        pending = client.call_async(request)
        rclpy.spin_until_future_complete(node, pending, timeout_sec=2)
        if not pending.done():
            raise RuntimeError(f"MoveIt timed out at sample {index}")
        result = pending.result()
        if not result.valid:
            contacts = [(c.contact_body_1, c.contact_body_2) for c in result.contacts]
            raise RuntimeError(f"Invalid robot state at sample {index}: {contacts}")
    return len(positions)


if __name__ == "__main__":
    stream = "--stream" in sys.argv
    rclpy.init()
    node = rclpy.create_node("tare_replay_preflight")
    try:
        if stream:
            client = None
            service = None
            for line in sys.stdin:
                data = json.loads(line)
                if client is None:
                    service = data["service"]
                    client = node.create_client(GetStateValidity, service)
                if data["service"] != service:
                    raise RuntimeError("Validity service changed")
                print(json.dumps({"checked": check(node, data, client)}), flush=True)
            sys.exit(0)
        data = json.load(sys.stdin)
        print(
            "Path checked with current joint feedback:",
            check(node, data),
            "samples",
            flush=True,
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()
