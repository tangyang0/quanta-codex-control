"""Offline EX001 arm reference. No ROS, SDK, host access or config writes."""

import argparse
import json
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation
from settings import MODELS, ROOT, profile

ARM = json.loads((ROOT / "config/arm6.json").read_text())
# In box.fk the two translations parallel to J1 are applied before the first rotation.
FK_OFFSET = np.array([0.0, 0.0, ARM["origins_m"][0][2] + ARM["origins_m"][1][2]])


def mount(tf):
    """Convert base_from_arm_base_link [x,y,z,qx,qy,qz,qw] to box.fk parameters."""
    rot = Rotation.from_quat(tf[3:])
    return dict(
        base_xyz=(np.asarray(tf[:3]) + rot.apply(FK_OFFSET)).tolist(),
        base_rpy=rot.as_euler("xyz").tolist(),
    )


def compare_urdf(path, config):
    """Report only the configured 6R chains. Never apply URDF limits automatically."""
    robot = ElementTree.parse(path).getroot()
    joints = {j.get("name"): j for j in robot.findall("joint")}
    results = {}
    for side in ("left", "right"):
        arm = config["arms"][side]
        geometry, bounds = [], []
        parent = None
        for i, name in enumerate(arm["joint_names"]):
            joint = joints.get(name)
            if joint is None:
                geometry.append(f"{name} missing")
                parent = None
                continue
            origin = joint.find("origin")

            def coords(key):
                return [
                    float(x)
                    for x in (
                        origin.get(key, "0 0 0") if origin is not None else "0 0 0"
                    ).split()
                ]

            axis = joint.find("axis")
            xyz = (
                [float(x) for x in axis.get("xyz").split()]
                if axis is not None
                else [1, 0, 0]
            )
            if parent and joint.find("parent").get("link") != parent:
                geometry.append(f"{name} has an intervening link")
            parent = joint.find("child").get("link")
            if joint.get("type") != "revolute" or not np.allclose(xyz, ARM["axes"][i]):
                geometry.append(f"{name} joint type or axis differs")
            if not np.allclose(coords("xyz"), ARM["origins_m"][i]) or not np.allclose(
                coords("rpy"), 0
            ):
                geometry.append(f"{name} origin differs")
            limit = joint.find("limit")
            if limit is not None:
                for field in ("lower", "upper"):
                    if field in limit.attrib:
                        declared = float(limit.get(field))
                        configured = arm[field][i]
                        if not np.isclose(declared, configured):
                            bounds.append(
                                dict(
                                    joint=name,
                                    field=field,
                                    urdf=declared,
                                    profile=configured,
                                )
                            )
        results[side] = dict(geometry_differences=geometry, limit_differences=bounds)
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=MODELS, default="wheeled")
    parser.add_argument("--urdf", type=Path, help="Local expanded URDF to compare")
    parser.add_argument(
        "--mount", nargs=7, type=float, metavar=("X", "Y", "Z", "QX", "QY", "QZ", "QW")
    )
    args = parser.parse_args()
    result = {}
    if args.urdf:
        result["comparison"] = compare_urdf(args.urdf, profile(name=args.profile))
    if args.mount:
        result["fk_frame_for_reference_chain"] = mount(args.mount)
    print(json.dumps(result or ARM, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
