"""Compose scene-specific plans from measured poses, without contacting the robot.

The caller observes the outcome of each segment before planning the next. This
module never imports the historical waypoints or starts a live session.
"""

import numpy as np
from manipulation import Pose
from manipulation.grasp import vertical_pick
from manipulation.plan import Segment
from manipulation.transport import carry, line


def _plan(segment):
    plan = dict(segment.as_plan(), task="weigh")
    keys = ("task_description", "observation") if (
        segment.config.get("task_description") or segment.config.get("observation")
    ) else ("setup", "scene")
    for key in keys:
        if key in segment.config:
            plan[key] = segment.config[key]
    if segment.config.get("weigh_policy"):
        from weigh203 import prepare
        return prepare(plan, segment.config)
    return plan


def batch(
    config,
    start,
    sites,
    drop,
    *,
    count,
    offset,
    clearance_z,
    hover_rotation,
    approach_m,
    transit_mps,
    contact_mps,
    opening,
    pinch,
    samples=6,
):
    """Pick at successive sites, release over the scale, then clear the display.

    Start in a known empty-handed hover. End above the next pick site so the
    gripper is off the scale. Each Pose is a calibrated TCP pose in base metres.
    """
    if not sites or count < 1:
        raise ValueError("Need a measured site and a positive batch count")

    def hover(site):
        return Pose([*site.xyz[:2], clearance_z], hover_rotation)

    plan = Segment(config, start, "left", "dose")
    plan.grip("open", opening)
    here = Pose.from_joints(plan.q, plan.arm)
    descent = np.linspace(transit_mps, contact_mps, samples + 1).tolist()
    for i in range(offset, offset + count):
        site = sites[i % len(sites)]
        if clearance_z < max(site.xyz[2] + approach_m, drop.xyz[2]):
            raise ValueError("Crossing height is below a target")
        above = hover(site)
        near = site.shifted([0, 0, approach_m])
        to_drop = carry(above, drop, clearance_z=clearance_z, samples=samples)
        if i == offset:
            plan.move(
                "align",
                carry(here, above, clearance_z=clearance_z, samples=samples),
                transit_mps,
            )
        plan.move(f"pick{i+1}", line(above, near, samples) + [site], descent)
        plan.grip("pinch", pinch)
        plan.move(
            f"carry{i+1}",
            [near] + line(near, above, samples) + to_drop,
            descent[::-1] + [transit_mps] * len(to_drop),
        )
        plan.grip("drop", opening)
        next_site = sites[(i + 1) % len(sites)]
        next_hover = hover(next_site)
        plan.move(
            f"clear{i+1}",
            carry(drop, next_hover, clearance_z=clearance_z, samples=samples),
            transit_mps,
        )
    return _plan(plan)


def trial(
    config, start, grasp, *, approach_m, test_lift_m, opening, close, contact_mps
):
    """From near the rim, straddle, grip, and test-lift. The next step needs observation."""
    above, contact, lifted = vertical_pick(
        grasp, approach_m=approach_m, test_lift_m=test_lift_m
    )
    plan = Segment(config, start, "right", "trial")
    plan.grip("openR", opening)
    plan.move("straddle", [above, contact], contact_mps)
    plan.grip("clamp", close)
    plan.move("testlift", [lifted], contact_mps)
    return _plan(plan)


def move_box(config, start, destination, *, clearance_z, speed, samples=14, returning=False):
    """Carry the held box to the level pose over the target or back to its seat."""
    plan = Segment(config, start, "right", "return_box" if returning else "move_box")
    here = Pose.from_joints(plan.q, plan.arm)
    plan.move(
        "cross",
        carry(here, destination, clearance_z=clearance_z, samples=samples),
        speed,
    )
    return _plan(plan)


def tilt(config, start, arc, *, speed=None, reverse=False):
    """Submit the entire measured pivot arc in one block, with no gripper action."""
    if len(arc) < 2:
        raise ValueError("Need the aligned pose and at least one turn target")
    if speed is None:
        from weigh203 import POLICIES, speeds
        if config.get("profile") != "desktop" or config.get("weigh_policy") not in POLICIES:
            raise ValueError("Specify speed without a desktop weighing policy")
        speed = speeds("upright" if reverse else "tilt", len(arc) - 1, 1)
    plan = Segment(config, start, "right", "upright" if reverse else "tilt")
    plan.move(plan.name, arc[-2::-1] if reverse else arc[1:], speed)
    return _plan(plan)


def release(config, start, withdraw, *, opening, speed):
    """After confirming the box is seated, open and retract."""
    plan = Segment(config, start, "right", "release")
    plan.grip("release", opening)
    plan.move("withdraw", [withdraw], speed)
    return _plan(plan)
