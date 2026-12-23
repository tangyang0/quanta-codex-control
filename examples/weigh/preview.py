"""Offline walkthrough with historical pick positions and a hypothetical receiver.

This code only returns measurements, never a plan to send to a robot.
"""

import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

from manipulation import Pose
from manipulation.grasp import rim_grasp, pick_sites
from manipulation.pour import pivot_path, edge_trace
from planning import path
from settings import ROOT
from . import workflow
from .strategy import observe


def preview():
    folder = Path(__file__).parent
    config = json.loads((ROOT / "config/wheeled.json").read_text())
    refs = json.loads((folder / "reference.json").read_text())
    case = json.loads((folder / "cases/20261215-metals.json").read_text())
    # Retrospective illustration, not a prediction made before the actual run.
    batches = case["facts"]["batches"]
    decisions = [observe([0, 0, 0], 0, prior=[batches])]
    for i, (n, net) in enumerate(batches):
        decisions.append(observe([net] * 3, n, batches=batches[:i], prior=[batches]))

    # Deliberately use an in-memory model. No SDK, ROS, SSH or local overrides.
    start = refs["hover"][0] + refs["transfer/above"][-1][6:]
    left, right = (config["arms"][s] for s in ("left", "right"))
    pickup = [Pose.from_joints(q, left) for q in refs["b2"][6::20]]
    sites = pick_sites(
        pickup[0], [1, 0, 0], [p.xyz[0] - pickup[0].xyz[0] for p in pickup]
    )
    drop = Pose.from_joints(refs["b2"][16], left)
    counts = {}

    def simulate(name, plan):
        plan["reference_only"] = True
        j = plan["arm"]
        active = slice(6 * j, 6 * j + 6)
        q = np.array(plan["start"][active])
        samples = []
        for _, steps in plan["parts"]:
            if isinstance(steps, list):
                p = path(q, steps, (left, right)[j], config["motion"])
                q = p[-1]
                samples.append(p)
        start[active] = q.tolist()
        trace = np.vstack(samples)
        counts[name] = len(trace)
        return trace

    simulate(
        "six_sites",
        workflow.batch(
            config,
            start,
            sites,
            drop,
            count=len(sites),
            offset=0,
            clearance_z=0.97,
            hover_rotation=Pose.from_joints(start[:6], left).rotation,
            approach_m=0.023,
            transit_mps=0.30,
            contact_mps=0.053,
            opening=0.28,
            pinch=0.005,
        ),
    )

    # This hypothetical tray is level, with a 180 mm distance between edges.
    # Substitute the observed grasp, receiver and dimensions on a new installation.
    orientation = Rotation.from_euler("xyz", [0, 48, -6], degrees=True).as_matrix()
    grasp = rim_grasp([0.606, -0.064, 0.873], [0.726, -0.064, 0.873], orientation)
    simulate(
        "trial",
        workflow.trial(
            config,
            start,
            grasp,
            approach_m=0.029,
            test_lift_m=0.015,
            opening=0.30,
            close=0.012,
            contact_mps=0.026,
        ),
    )
    free = grasp.xyz + [0, 0.18, 0.02]
    receiver = np.array([0.67, -0.225, 0.825])
    clearance = 0.075
    arc = pivot_path(
        grasp, free, receiver, clearance_m=clearance, angle_deg=80, samples=20
    )
    simulate(
        "across", workflow.move_box(config, start, arc[0], clearance_z=0.93, speed=0.12)
    )
    turning = simulate("tilt", workflow.tilt(config, start, arc, speed=0.04))
    edge = edge_trace(turning, right, grasp.to_tool(free))
    deviation = np.linalg.norm(edge - (receiver + [0, 0, clearance]), axis=1)
    simulate("upright", workflow.tilt(config, start, arc, speed=0.06, reverse=True))
    simulate(
        "replace", workflow.move_box(config, start, grasp, clearance_z=0.93, speed=0.10)
    )
    simulate(
        "release",
        workflow.release(
            config, start, grasp.shifted([0, 0, 0.04]), opening=0.255, speed=0.04
        ),
    )
    return dict(
        mode="offline",
        historical_decisions=decisions,
        planned_samples=counts,
        simulated_max_edge_error_mm=round(1000 * float(deviation.max()), 3),
    )
