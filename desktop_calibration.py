"""Reconstruct a candidate workcell from saved factory extrinsics and table observations."""

import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from box import fk
from settings import profile


def unit(x):
    return x / np.linalg.norm(x)


def estimate(m, planes, arms, angles):
    # Camera <- zero-pose flange <- mounting plane. Verify the zero-pose
    # assumption by comparing live projections against independent landmarks.
    z = unit(np.mean([p["normal"] for p in planes], 0))
    h = np.mean([p["offset_m"] for p in planes])
    base = {}
    for s in ("left", "right"):
        a = np.eye(4)
        a[:3, 3], a[:3, :3] = fk(
            np.zeros(6),
            {"base_xyz": [0, 0, 0.1155], "base_rpy": [0] * 3, "tool_xyz": [0] * 3},
        )
        base[s] = (
            np.linalg.inv(m["M_" + s + "_to_head"])
            @ m["M_gripper_to_cam" + s[0].upper()]
            @ np.linalg.inv(a)
        )
    # World origin: midpoint projected onto tabletop. +X forward, +Y left.
    mid = (base["left"][:3, 3] + base["right"][:3, 3]) / 2
    x = unit(np.cross(base["left"][:3, 3] - base["right"][:3, 3], z))
    cam = np.eye(4)
    cam[:3, :3] = np.column_stack((x, np.cross(z, x), z))
    cam[:3, 3] = mid - z * (z @ mid + h)
    model = {}
    for s, b in base.items():
        w = np.linalg.inv(cam) @ b
        rpy = Rotation.from_matrix(w[:3, :3]).as_euler("xyz")
        arm = dict(arms[s], base_xyz=w[:3, 3] + 0.1155 * w[:3, 2], base_rpy=rpy)
        tip = cam @ np.r_[fk(angles[s], arm)[0], 1.0]
        u, v = tip[:2] / tip[2]
        k1, k2, p1, p2, k3 = planes[0]["distortion"][:5]
        r = u * u + v * v
        d = 1 + k1 * r + k2 * r * r + k3 * r**3
        uv = np.array(planes[0]["intrinsic"]) @ [
            u * d + 2 * p1 * u * v + p2 * (r + 2 * u * u),
            v * d + p1 * (r + 2 * v * v) + 2 * p2 * u * v,
            1,
        ]
        model[s] = {
            "mount_xyz": w[:3, 3].tolist(),
            "base_xyz": arm["base_xyz"].tolist(),
            "base_rpy": rpy.tolist(),
            "tip_pixel": uv[:2].tolist(),
        }
    return {"verified": False, "world_to_camera": cam.tolist(), "arms": model}


if __name__ == "__main__":
    root = Path(sys.argv[1])
    read = lambda name: json.loads((root / name).read_text())
    planes = [json.loads(f.read_text()) for f in sorted(root.glob("plane*.json"))]
    if len(planes) < 3 or any(p["p95_mm"] > 8 for p in planes):
        raise ValueError("Need three consistent plane samples")
    result = estimate(
        read("matrices.json"),
        planes,
        profile(name="desktop")["arms"],
        read("pose.json"),
    )
    print(json.dumps(result, indent=2, allow_nan=False))
