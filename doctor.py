"""Offline by default. --robot reads robot-local services without claiming control."""

import grpc
import argparse
import json
import socket
import subprocess
import urllib.request
from contextlib import ExitStack
from settings import container, profile, select, MODELS, verify_model, identify
from robot_sdk.quanta_sdk import SDK, JointStream, warn_gripper_status
from planning import feedback


def inspect_robot(c, full=False):
    with ExitStack() as stack:
        sdk = SDK()
        stack.callback(sdk.close)
        print("Model confirmed", verify_model(sdk, c))
        result = sdk.call(
            "RobotStatus",
            "GetRobotStatus",
            "xr.sdk.GetRobotStatusReply",
            sdk.message("xr.sdk.GetRobotStatusRequest"),
            timeout=3,
        )
        d = json.loads(result.json)
        warn_gripper_status(d)
        print(
            "Emergency stop:",
            d["safety"]["emergency_stop_active"],
            "Controller occupied:",
            bool(d["execution"]["control_owner"]),
        )
        for side in ("left", "right"):
            for device in ("arm", "gripper"):
                key = side + "_" + device
                try:
                    sub = JointStream(
                        sdk, "/" + key + "/joint_states", wait_initial=device == "arm"
                    )
                    stack.callback(sub.close)
                    print(key, feedback(key, sub.read(wait=0.5), c)[0].tolist())
                except (RuntimeError, ValueError, KeyError, grpc.RpcError) as exc:
                    if device != "gripper":
                        raise
                    print("WARNING", key, exc)
    vendor = c.get("planner") == "trajectory_planning"
    for role, services in [
        ("tools", ["/quanta580/trajectory_planning" if vendor else "/check_state_validity"]),
        (
            "client",
            [
                "/realtime_controller_manager/" + x
                for x in ("switch_controller_mode", "is_robot_at_home")
            ],
        ),
    ]:
        if role == "client" and not full:
            continue
        setup = (
            "source /opt/ros/jazzy/setup.bash && source /opt/xr/core/install/setup.bash"
            if role == "tools"
            else "source /opt/xr/bot/setup.bash"
        )
        query = setup + " && ros2 service list"
        names = subprocess.check_output(
            ["docker", "exec", container(c, role), "bash", "-lc", query],
            text=True,
            timeout=15,
        ).splitlines()
        for service in services:
            if service not in names:
                raise RuntimeError("Not found: " + service)
            print("Found", service)
    if vendor:
        from vendor_path import require_spacing
        require_spacing(c)
    if not full:
        return
    if c.get("camera_topics"):
        print("ROS camera topics", c["camera_topics"])
        return
    for k in ("front", "left", "right"):
        try:
            with urllib.request.urlopen(c["camera_url"] + k, timeout=3) as stream:
                print(k, "JPEG" if b"\xff\xd8" in stream.read(4096) else "check format")
        except OSError as exc:
            print("Optional camera unavailable", k, exc)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", action="store_true")
    parser.add_argument("--profile", choices=MODELS)
    parser.add_argument("--identify", action="store_true")
    parser.add_argument(
        "--all", action="store_true", help="Include cameras and enabled homing services"
    )
    opts = parser.parse_args()
    if opts.identify:
        sdk = SDK()
        try:
            actual = identify(sdk)
            print(
                "SDK model",
                actual,
                next((k for k, v in MODELS.items() if v == actual), "unsupported"),
            )
        finally:
            sdk.close()
        raise SystemExit()
    if opts.robot and not opts.profile:
        parser.error("--robot needs --profile")
    if opts.profile:
        select(opts.profile)
    c = profile()
    print(c["profile"], "Host", socket.gethostname())
    if opts.robot:
        inspect_robot(c, opts.all)
    else:
        from google.protobuf.descriptor_pb2 import FileDescriptorSet
        from settings import ROOT

        files = FileDescriptorSet.FromString(
            (ROOT / "robot_sdk/sdk_descriptor.pb").read_bytes()
        )
        if not files.file:
            raise RuntimeError("Empty SDK descriptor")
        print("Offline only. Protocol files:", len(files.file))
