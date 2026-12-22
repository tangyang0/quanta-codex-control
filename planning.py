import numpy as np
from scipy.ndimage import gaussian_filter1d
from box import fk
from motion_defaults import HZ, FREE_AIR_MPS


def feedback(key, d, c):
    side, kind = key.split("_")
    if kind == "arm" and d["names"] != c["arms"][side]["joint_names"]:
        raise ValueError("Unexpected joint order " + key)
    q, v = (np.asarray(d[k], float) for k in ("positions", "velocities"))
    if (
        q.shape != ((6,) if kind == "arm" else (1,))
        or not np.isfinite(q).all()
        or not np.isfinite(v).all()
    ):
        raise ValueError("Invalid feedback " + key)
    return q, v


def vector(q, n):
    a = np.asarray(q)
    if a.shape != (n,) or a.dtype.kind not in "fiu" or not np.isfinite(a).all():
        raise ValueError("Expected finite joint vector")
    return a


def validate(plan):
    if type(plan["arm"]) != int or plan["arm"] not in (0, 1) or not plan["parts"]:
        raise ValueError("Invalid arm or empty plan")
    vector(plan["start"], 12)
    for i, (name, steps) in enumerate(plan["parts"]):
        if name == "home":
            if i != len(plan["parts"]) - 1 or steps != 0:
                raise ValueError("Homing must be final")
        elif isinstance(steps, list):
            if not steps:
                raise ValueError("Empty path")
            for v, q in steps:
                if type(v) not in (int, float) or not 0.001 <= v <= FREE_AIR_MPS:
                    raise ValueError("Invalid speed")
                vector(q, 6)
        elif type(steps) not in (int, float) or not 0 <= steps <= 0.31:
            raise ValueError("Unknown action or gripper target")


def ticks(dt):
    return int(np.ceil(dt * HZ - 1e-9))


def path(q, steps, bounds):
    out = [q]
    for v, r in steps:
        r = np.array(r)
        d = max(abs(r - q))
        if d < 1e-6:
            continue
        p = np.array([fk(g)[0] for g in np.linspace(q, r, 11)])
        dt = max(
            0.065,
            10
            * np.linalg.norm(np.diff(p, axis=0), axis=1).max()
            / min(v, FREE_AIR_MPS),
            d / 1.12,
        )
        if len(out) + ticks(dt) > 120000:
            raise ValueError("Path too long")
        out.extend(np.linspace(q, r, ticks(dt) + 1)[1:])
        q = r
    if len(out) > 120000:
        raise ValueError("Path too long")
    p = np.array(out)
    for sigma in range(10, 70, 2):
        y = gaussian_filter1d(
            np.pad(p, ((sigma * 3, sigma * 3), (0, 0)), mode="edge"),
            sigma,
            axis=0,
            mode="nearest",
            truncate=3,
        )
        if np.abs(np.diff(y, 2, axis=0)).max() * HZ**2 < 3.91:
            break
    else:
        raise RuntimeError("acceleration")
    if np.any(y < bounds["lower"]) or np.any(y > bounds["upper"]):
        raise RuntimeError("joint limits")
    return y
