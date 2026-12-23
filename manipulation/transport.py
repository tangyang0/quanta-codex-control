"""Position and orientation waypoints for the existing Quanta joint planner."""

import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from box import solve
from . import Pose


def line(start, end, samples):
    """Interpolate TCP position and shortest rotation, excluding the starting pose."""
    if samples < 1:
        raise ValueError("At least one sample is needed")
    turns = Slerp([0, 1], Rotation.from_matrix([start.rotation, end.rotation]))
    return [
        Pose(start.xyz + (end.xyz - start.xyz) * f, turns(f).as_matrix())
        for f in np.linspace(0, 1, samples + 1)[1:]
    ]


def carry(start, end, *, clearance_z, samples):
    """Lift, cross no lower than the requested TCP height, then lower."""
    clearance_z = max(clearance_z, start.xyz[2], end.xyz[2])
    a, b = start.xyz.copy(), end.xyz.copy()
    a[2] = b[2] = clearance_z
    poses = [Pose(a, start.rotation)] if start.xyz[2] < clearance_z else []
    poses.extend(line(Pose(a, start.rotation), Pose(b, end.rotation), samples))
    if end.xyz[2] < clearance_z:
        poses.append(end)
    return poses


def joint_steps(q, arm, poses, speed, *, tolerance=0.0003):
    """Seed each IK solve from its predecessor. Return planning.path-compatible steps.

    The solver residual combines metres and rotation error weighted by 0.15 m/rad,
    as in the earlier transfer code. No commands or connection are made here.
    """
    poses = list(poses)
    speeds = [speed] * len(poses) if np.isscalar(speed) else speed
    steps = []
    for i, (pose, v) in enumerate(zip(poses, speeds, strict=True)):
        q, residual = solve(q, pose.xyz, pose.rotation, arm)
        if not residual <= tolerance:
            raise ValueError(f"IK failed at waypoint {i}, residual {residual:.6g}")
        steps.append([float(v), q.tolist()])
    return steps
