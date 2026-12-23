"""Numerical helpers for observed G1 particle picks. No actuator access."""

import numpy as np
from box import fk, rot
from planning import vector


def paced_step(q, goal, arm, speed, *, joint_rate=0.42):
    """Match planning.path's 10 intervals and slow rotation-heavy legs.

    Append the result to a shared list of steps for continuous motion.
    Pass that list through the ordinary planner and collision checker.
    """
    start, end = (vector(v, 6).astype(float) for v in (q, goal))
    span = np.max(np.abs(end - start))
    if span < 1e-6:
        return None
    xyz = [fk(row, arm)[0] for row in np.linspace(start, end, 11)]
    arc = 10 * np.linalg.norm(np.diff(xyz, axis=0), axis=1).max()
    return [float(min(speed, joint_rate * arc / span)), end.tolist()]


def tip_depths(q, gap, arm, cloud_mm, fingers, *, radius_mm=11):
    """Return estimated depth below the local surface for each tip in mm.

    Use current feedback, registered material-only points and gripper.json
    finger geometry. Positive estimates are not physical contact evidence.
    Missing data gives NaN so a depth comparison cannot authorize closing.
    """
    cloud = np.asarray(cloud_mm, dtype=float).reshape(-1, 3)
    pos, frame = fk(vector(q, 6), dict(arm, tool_xyz=[0, 0, 0]))
    depths = []
    for side in ("left", "right"):
        spec = fingers[side]
        angle = spec["multiplier"] * gap + spec["offset_rad"]
        local = np.array(spec["pivot_m"]) + rot("z", angle) @ spec["tip_m"]
        tip = (pos + frame @ local) * 1000
        near = cloud[np.linalg.norm(cloud[:, :2] - tip[:2], axis=1) < radius_mm, 2]
        depths.append(np.percentile(near, 30) - tip[2] if len(near) >= 6 else np.nan)
    return np.array(depths)
