import numpy as np
from scipy.ndimage import gaussian_filter1d
from box import fk
from motion_defaults import HZ, FREE_AIR_MPS


def feedback(key, d, c):
    side, kind = key.split("_")
    q = np.asarray(d["positions"], float)
    v = np.asarray(d.get("velocities", []))  # Not used for position control.
    if q.shape != ((6,) if kind == "arm" else (1,)) or not np.isfinite(q).all():
        raise ValueError("Invalid feedback " + key)
    if kind == "arm" and d.get("names"):
        order = [d["names"].index(n) for n in c["arms"][side]["joint_names"]]
        q = q[order]
        if v.shape == q.shape:
            v = v[order]
    return q, v


def vector(q, n):
    a = np.asarray(q)
    if a.shape != (n,) or a.dtype.kind not in "fiu" or not np.isfinite(a).all():
        raise ValueError("Expected finite joint vector")
    return a


def validate(plan, c=None):
    if type(plan["arm"]) != int or plan["arm"] not in (0, 1) or not plan["parts"]:
        raise ValueError("Invalid arm or empty plan")
    vector(plan["start"], 12)
    for name, steps in plan["parts"]:
        if name == "home":
            break  # Mode 9 ends the session.
        elif isinstance(steps, list):
            if not steps:
                raise ValueError("Empty path")
            for v, q in steps:
                if type(v) not in (int, float) or not np.isfinite(v) or v <= 0:
                    raise ValueError("Invalid speed")
                vector(q, 6)
        else:
            limit = 0.31 if c is None else min(1.526, c["motion"]["grip_max"])
            if type(steps) not in (int, float) or not 0 <= steps <= limit:
                raise ValueError("Unknown action or gripper target")


def ticks(dt):
    return int(np.ceil(dt * HZ - 1e-9))


def path(q, steps, bounds, motion=None):
    lower, upper = (vector(bounds[k], 6) for k in ("lower", "upper"))
    if np.any(lower >= upper):
        raise ValueError("Invalid joint limits")
    limits = dict(tcp_mps=FREE_AIR_MPS, joint_rad_s=1.12, joint_rad_s2=3.91)
    motion = motion or limits
    motion = {key: min(motion.get(key, cap), cap) for key, cap in limits.items()}
    if any(not np.isfinite(value) or value <= 0 for value in motion.values()):
        raise ValueError("Motion parameters must be positive and finite")
    # A fixed SE(3) transform preserves distances. Compute speed in the
    # arm frame, without inventing a desktop installation pose.
    arm = dict(
        base_xyz=[0, 0, 0],
        base_rpy=[0, 0, 0],
        tool_xyz=bounds.get("tool_xyz", [0.217, 0, -0.010]),
    )
    vector(arm["tool_xyz"], 3)
    out = [q]
    for v, r in steps:
        r = np.array(r)
        d = max(abs(r - q))
        if d < 1e-6:
            continue
        p = np.array([fk(g, arm)[0] for g in np.linspace(q, r, 11)])
        dt = max(
            0.065,
            10
            * np.linalg.norm(np.diff(p, axis=0), axis=1).max()
            / min(v, motion["tcp_mps"]),
            d / motion["joint_rad_s"],
        )
        out.extend(np.linspace(q, r, ticks(dt) + 1)[1:])
        q = r
    p = np.array(out)
    for sigma in range(10, 70, 2):
        y = gaussian_filter1d(
            np.pad(p, ((sigma * 3, sigma * 3), (0, 0)), mode="edge"),
            sigma,
            axis=0,
            mode="nearest",
            truncate=3,
        )
        if np.abs(np.diff(y, 2, axis=0)).max() * HZ**2 < motion["joint_rad_s2"]:
            break
    else:
        raise RuntimeError("acceleration")
    if np.any(y < lower) or np.any(y > upper):
        raise RuntimeError("joint limits")
    return y
