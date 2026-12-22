"""Offline by default. --robot reads robot-local services without claiming control."""

import argparse
import json
import socket
import subprocess
import urllib.request
from contextlib import ExitStack
from settings import profile
from robot_sdk.quanta_sdk import SDK, JointStream
from planning import feedback


def inspect_robot(c):
    with ExitStack() as stack:
        sdk = SDK()
        stack.callback(sdk.close)
        result = sdk.call(
            "RobotStatus",
            "GetRobotStatus",
            "xr.sdk.GetRobotStatusReply",
            sdk.message("xr.sdk.GetRobotStatusRequest"),
            timeout=3,
        )
        d = json.loads(result.json)
        print(
            "Emergency stop:",
            d["safety"]["emergency_stop_active"],
            "Controller occupied:",
            bool(d["execution"]["control_owner"]),
        )
        for side in ("left", "right"):
            for device in ("arm", "gripper"):
                key = side + "_" + device
                sub = JointStream(sdk, "/" + key + "/joint_states")
                stack.callback(sub.close)
                print(key, feedback(key, sub.read(wait=0.5), c)[0].tolist())
    query = "source /opt/xr/bot/setup.bash && ros2 service list"
    for role, services in [
        ("tools", ["/check_state_validity"]),
        (
            "client",
            [
                "/realtime_controller_manager/" + x
                for x in ("switch_controller_mode", "is_robot_at_home")
            ],
        ),
    ]:
        names = subprocess.check_output(
            ["docker", "exec", c["containers"][role], "bash", "-lc", query],
            text=True,
            timeout=15,
        ).splitlines()
        for service in services:
            if service not in names:
                raise RuntimeError("Not found: " + service)
            print("Found", service)
    for k in ("front", "left", "right"):
        try:
            with urllib.request.urlopen(
                "http://127.0.0.1:8088/api/camera/" + k, timeout=3
            ) as stream:
                print(k, "JPEG" if b"\xff\xd8" in stream.read(4096) else "check format")
        except OSError as exc:
            print("Optional camera unavailable", k, exc)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot", action="store_true")
    opts = parser.parse_args()
    c = profile()
    print("Host", socket.gethostname(), "containers", c["containers"])
    if opts.robot:
        inspect_robot(c)
    else:
        from google.protobuf.descriptor_pb2 import FileDescriptorSet
        from settings import ROOT

        files = FileDescriptorSet.FromString(
            (ROOT / "robot_sdk/sdk_descriptor.pb").read_bytes()
        )
        if not files.file:
            raise RuntimeError("Empty SDK descriptor")
        print("Offline only. Protocol files:", len(files.file))
