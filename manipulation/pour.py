"""Plan rotation about the free edge of a rigidly held container."""

import numpy as np
from scipy.spatial.transform import Rotation
from . import Pose


def pivot_path(
    grasp,
    free_edge,
    receiver_rim_center,
    *,
    clearance_m,
    angle_deg,
    samples,
    held_edge=None
):
    """Align the free edge over the receiver and lift the held side as the tray turns.

    All three landmarks are in the base frame. free_edge and held_edge describe the
    level source at grasp. The first returned pose is the aligned, level pose.
    """
    free = np.asarray(free_edge, float)
    held = grasp.xyz if held_edge is None else np.asarray(held_edge, float)
    axis = np.cross(held - free, [0, 0, 1])
    length = np.linalg.norm(axis)
    if not length or samples < 1 or angle_deg <= 0 or clearance_m < 0:
        raise ValueError(
            "Need distinct edges, positive tilt and samples, nonnegative rim clearance"
        )
    pivot = np.asarray(receiver_rim_center, float) + [0, 0, clearance_m]
    lever = grasp.to_tool(free)
    poses = []
    for angle in np.linspace(0, np.deg2rad(angle_deg), samples + 1):
        orientation = (
            Rotation.from_rotvec(axis * (angle / length)).as_matrix() @ grasp.rotation
        )
        poses.append(Pose(pivot - orientation @ lever, orientation))
    return poses


def edge_trace(joint_samples, arm, edge_in_tool):
    """Predict a fixed point's path from interpolated joints, including corner smoothing."""
    return np.array(
        [Pose.from_joints(q, arm).to_base(edge_in_tool) for q in joint_samples]
    )
