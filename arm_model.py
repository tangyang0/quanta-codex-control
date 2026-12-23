"""Offline Quanta assembly and tool models. No ROS, SDK or config writes."""

import argparse
import hashlib
import json
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation
from box import fk
from settings import MODELS, ROOT, profile

ARM = json.loads((ROOT / "config/arm6.json").read_text())
ASSEMBLIES = json.loads((ROOT / "config/assemblies.json").read_text())
GRIPPER = json.loads((ROOT / "config/gripper.json").read_text())
# In box.fk the two translations parallel to J1 are applied before the first rotation.
FK_OFFSET = np.array([0.0, 0.0, ARM["origins_m"][0][2] + ARM["origins_m"][1][2]])


def mount(tf):
    """Convert base_from_arm_base_link [x,y,z,qx,qy,qz,qw] to box.fk parameters."""
    rot = Rotation.from_quat(tf[3:])
    return dict(
        base_xyz=(np.asarray(tf[:3]) + rot.apply(FK_OFFSET)).tolist(),
        base_rpy=rot.as_euler("xyz").tolist(),
    )


def _frames(root, specs, transform, lift=None, lift_m=None):
    """Compose child-to-parent poses, independent of their order in JSON."""
    frames = {root: transform}

    def at(child):
        if child not in frames:
            edge = specs[child]
            matrix = np.eye(4)
            matrix[:3, :3] = Rotation.from_euler("xyz", edge["rpy_rad"]).as_matrix()
            matrix[:3, 3] = edge["xyz_m"]
            if lift and child == lift["frame"]:
                height = lift["reference_m"] if lift_m is None else lift_m
                matrix[:3, 3] += matrix[:3, :3] @ lift["axis"] * height
            frames[child] = at(edge["parent"]) @ matrix
        return frames[child]

    for name in specs:
        at(name)
    return frames


def assembly_frames(name, lift_m=None):
    """Root-from-link transforms. The wheeled head is at zero yaw and pitch."""
    model = ASSEMBLIES[name]
    if lift_m is not None and "lift" not in model:
        raise ValueError("The desktop fixture has no lift")
    return _frames(model["root"], model["frames"], np.eye(4), model.get("lift"), lift_m)


def nominal_profile(name, lift_m=None):
    """Build an offline box.fk/solve and planning.path config, ignoring .local files."""
    frames = assembly_frames(name, lift_m)
    config = json.loads((ROOT / f"config/{name}.json").read_text())
    tool = _frames("link6", GRIPPER["frames"], np.eye(4))["tcp"]
    for side, link in ASSEMBLIES[name]["mounts"].items():
        t = frames[link]
        quat = Rotation.from_matrix(t[:3, :3]).as_quat()
        config["arms"][side].update(
            mount([*t[:3, 3], *quat]), tool_xyz=tool[:3, 3].tolist()
        )
    return config


def tool_frames(q, arm):
    """Root-from-flange and G1 camera poses. A tool_xyz override moves only the TCP."""
    flange = np.eye(4)
    flange[:3, 3], flange[:3, :3] = fk(q, dict(arm, tool_xyz=[0, 0, 0]))
    poses = _frames("link6", GRIPPER["frames"], flange)
    poses["tcp"][:3, 3] = flange[:3, 3] + flange[:3, :3] @ arm["tool_xyz"]
    return poses


def finger_tips(motor_rad):
    """G1 tip frame origins in the gripper frame, not the rubber surface gap."""
    tips = {}
    for side, finger in GRIPPER["fingers"].items():
        angle = motor_rad * finger["multiplier"] + finger["offset_rad"]
        rotation = Rotation.from_rotvec(np.array(GRIPPER["finger_axis"]) * angle)
        tips[side] = finger["pivot_m"] + rotation.apply(finger["tip_m"])
    return tips


def nominal_report(name, lift_m=None, left=None, right=None):
    model = ASSEMBLIES[name]
    config = nominal_profile(name, lift_m)
    frames = assembly_frames(name, lift_m)
    result = dict(
        profile=name,
        root=model["root"],
        scope=model["scope"],
        spacing_m=model["spacing_m"],
    )
    if "lift" in model:
        result["lift_m"] = model["lift"]["reference_m"] if lift_m is None else lift_m

    def pose(t):
        return dict(
            xyz_m=t[:3, 3].round(10).tolist(),
            rpy_rad=Rotation.from_matrix(t[:3, :3]).as_euler("xyz").round(10).tolist(),
        )

    result["assembly"] = {k: pose(t) for k, t in frames.items() if k != model["root"]}
    for side, q in (("left", left), ("right", right)):
        arm = config["arms"][side]
        if q is None:
            q = [0] * 6
        result[side] = dict(
            joints_rad=list(q),
            fk_base_xyz_m=np.round(arm["base_xyz"], 10).tolist(),
            fk_base_rpy_rad=arm["base_rpy"],
        )
        result[side].update({k: pose(t) for k, t in tool_frames(q, arm).items()})
    return result


def _compare_desktop_mounts(robot):
    """The published FX001 slave URDF stops at two rigid arm mounts."""
    by_child = {j.find("child").get("link"): j for j in robot.findall("joint")}
    differences = []
    for name, spec in ASSEMBLIES["desktop"]["frames"].items():
        joint = by_child.get(name)
        if joint is None:
            differences.append(f"{name} missing")
            continue
        if (
            joint.get("type") != "fixed"
            or joint.find("parent").get("link") != spec["parent"]
        ):
            differences.append(f"{name} parent or type differs")
        origin = joint.find("origin")
        for key, field in (("xyz", "xyz_m"), ("rpy", "rpy_rad")):
            raw = origin.get(key, "0 0 0") if origin is not None else "0 0 0"
            if not np.allclose(
                [float(v) for v in raw.split()], spec[field], rtol=0, atol=1e-8
            ):
                differences.append(f"{name} {key} differs")
    return dict(
        scope="FX001 mounting and camera frames only", geometry_differences=differences
    )


def compare_urdf(path, config):
    """Compare a desktop fixture or the configured 6R chains. Never apply limits."""
    robot = ElementTree.parse(path).getroot()
    joints = {j.get("name"): j for j in robot.findall("joint")}
    if (
        config.get("profile") == "desktop"
        and robot.get("name") == "01_fx001_slave_a_asm.SLDASM"
        and not any(j.get("type") == "revolute" for j in joints.values())
    ):
        return _compare_desktop_mounts(robot)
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
    parser.add_argument(
        "--nominal",
        action="store_true",
        help="Compute both arm poses with the offline assembly. Default joints are zero.",
    )
    parser.add_argument(
        "--lift-m", type=float, help="Wheeled lift position in metres (default 0.400)"
    )
    for side in ("left", "right"):
        parser.add_argument(
            "--" + side,
            nargs=6,
            type=float,
            metavar="RAD",
            help=side + " joint angles for offline FK",
        )
    parser.add_argument(
        "--grip-rad", type=float, help="G1 motor angle for modeled finger tip spacing"
    )
    parser.add_argument("--urdf", type=Path, help="Local expanded URDF to compare")
    parser.add_argument(
        "--mount", nargs=7, type=float, metavar=("X", "Y", "Z", "QX", "QY", "QZ", "QW")
    )
    args = parser.parse_args()
    result = {}
    if args.nominal or args.left or args.right or args.lift_m is not None:
        if args.lift_m is not None and "lift" not in ASSEMBLIES[args.profile]:
            parser.error("--lift-m applies only to the wheeled model")
        result["nominal"] = nominal_report(
            args.profile, args.lift_m, args.left, args.right
        )
    if args.grip_rad is not None:
        tips = finger_tips(args.grip_rad)
        result["gripper"] = dict(
            model=GRIPPER["model"],
            motor_rad=args.grip_rad,
            tip_origins_m={k: v.tolist() for k, v in tips.items()},
            tip_separation_m=float(np.linalg.norm(tips["left"] - tips["right"])),
            urdf_range_rad=GRIPPER["motor"]["urdf_range_rad"],
            controller_reference=GRIPPER["controller_reference"],
            template_grip_max_rad=nominal_profile(args.profile)["motion"]["grip_max"],
        )
    if args.urdf:
        digest = hashlib.sha256(args.urdf.read_bytes()).hexdigest()
        result["sha256"] = digest
        result["same_file_as_reference"] = digest == ASSEMBLIES[args.profile]["sha256"]
        result["comparison"] = compare_urdf(args.urdf, profile(name=args.profile))
    if args.mount:
        result["fk_frame_for_reference_chain"] = mount(args.mount)
    print(json.dumps(result or ARM, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
