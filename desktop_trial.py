"""Desktop plan builders. Running this module only rehearses the 5 mm lift."""

import socket
from contextlib import closing

import numpy as np

from box import fk, solve
from planning import path, validate, vector
from robot_sdk.quanta_sdk import SDK
from settings import profile, verify_model
from workcell import audit, geometry


def lift_plan(c, start):
    q = vector(start, 12)[6:].astype(float)
    arm = c["arms"]["right"]
    p, r = fk(q, arm)
    target, err = solve(q, p + [0, 0, 0.005], r, arm)
    if not np.isfinite(err) or err > 0.00005 or np.max(abs(target - q)) > 0.035:
        raise ValueError("Lift would require excessive joint motion or pose error")
    steps = [[0.005, target.tolist()]]
    plan = {
        "profile": "desktop",
        "arm": 1,
        "start": list(start),
        "name": "inspect_right_lift_5mm",
        "parts": [["lift", steps]],
    }
    validate(plan, c)
    curve = path(q, steps, arm, c["motion"])
    points = np.array([fk(v, arm)[0] - p for v in curve])
    if (
        np.max(np.linalg.norm(points[:, :2], axis=1)) > 0.00025
        or np.min(points[:, 2]) < -0.00005
        or np.max(points[:, 2]) > 0.00505
        or np.linalg.norm(points[-1] - [0, 0, 0.005]) > 0.00005
        or np.max(np.linalg.norm(np.diff(points, axis=0), axis=1)) * 200 > 0.00505
    ):
        raise RuntimeError("TCP envelope exceeded")
    return plan, curve


def rehearse():
    c = profile(name="desktop")
    if socket.gethostname() != c["hostname"]:
        raise RuntimeError("Run on selected robot via SSH")
    geometry(c)
    with closing(SDK()) as sdk:
        verify_model(sdk, c)
        if (
            sdk.call("System", "GetStaticInfo", "xr.sdk.RobotStaticInfo").device_sn
            != c["device_sn"]
        ):
            raise RuntimeError("Robot serial mismatch")
        start = []
        for side in ("left", "right"):
            js = sdk.call(
                side.title() + "ArmController",
                "GetJointStates",
                "sensor_msgs.JointState",
            )
            if list(js.name) != c["arms"][side]["joint_names"]:
                raise RuntimeError("Unexpected feedback")
            start.extend(js.position)
    _, curve = lift_plan(c, start)
    rows = [start[:6] + row.tolist() for row in curve]
    audit(c, start, rows)
    print(f"READ ONLY: right +5 mm, {len(rows)} samples, no SDK commands sent")


def grip_plan(c, start, close_only=False):
    plan = dict(profile="desktop", arm=1, start=list(start),
                name="inspect_right_grip", parts=[["open", 0.08], ["close", 0.0]])
    if close_only:
        plan.update(name="inspect_right_close", parts=[["close", 0.0]])
    validate(plan, c)
    return plan


def full_open_plan(c, start):
    plan = dict(profile="desktop", arm=1, start=list(start),
                name="inspect_right_full_open", parts=[["open", 1.526]])
    validate(plan, c)
    return plan


def trial_plan(c, start, action):
    if c["profile"] != "desktop":
        raise ValueError("Desktop trials require the desktop profile")
    if action == "first-lift":
        return lift_plan(c, start)[0]
    if action == "full-open":
        return full_open_plan(c, start)
    if action in ("first-grip", "trial-close"):
        return grip_plan(c, start, action == "trial-close")
    raise ValueError("Unknown trial")


if __name__ == "__main__":
    rehearse()
