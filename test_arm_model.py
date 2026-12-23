"""Compare the fast analytical model against an independently composed URDF chain."""

import json
import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation
from arm_model import (
    ARM,
    ASSEMBLIES,
    GRIPPER,
    assembly_frames,
    compare_urdf,
    finger_tips,
    mount,
    nominal_profile,
    nominal_report,
    tool_frames,
)
from box import fk, solve
from planning import path
from settings import ROOT


class ArmModel(unittest.TestCase):
    def test_nominal_mounts_and_zero_tcp(self):
        for name, x, y, z in [
            ("wheeled", 0.192, 0.266, 0.760),
            ("desktop", 0, 0.290, 0.030),
        ]:
            config = nominal_profile(name)
            report = nominal_report(name)
            frames = assembly_frames(name)
            self.assertAlmostEqual(report["spacing_m"], y * 2)
            for side, sign in (("left", 1), ("right", -1)):
                base = frames[ASSEMBLIES[name]["mounts"][side]]
                np.testing.assert_allclose(base[:3, 3], [x, sign * y, z])
                arm = config["arms"][side]
                np.testing.assert_allclose(arm["base_xyz"], [x, sign * y, z + 0.1155])
                expected = [x + 0.3355, sign * y, z + 0.171]
                np.testing.assert_allclose(report[side]["tcp"]["xyz_m"], expected)
                np.testing.assert_allclose(report[side]["tcp"]["rpy_rad"], [0, 0, 0])
                np.testing.assert_allclose(fk(np.zeros(6), arm)[0], expected)
            self.assertNotIn("motion_enabled", config)

    def test_lift_and_camera_frames(self):
        a, b = (assembly_frames("wheeled", h) for h in [0, 0.4])
        for key in [
            "left_arm_base_link",
            "right_arm_base_link",
            "camera_head_front_color_optical_frame",
        ]:
            np.testing.assert_allclose(b[key][:3, 3] - a[key][:3, 3], [0, 0, 0.4])
        self.assertAlmostEqual(
            nominal_report("wheeled", 0)["left"]["tcp"]["xyz_m"][2], 0.531
        )
        desktop = assembly_frames("desktop")
        np.testing.assert_allclose(
            desktop["camera_link"][:3, 3],
            [0.0821111114314015, -0.00787, 0.5500064926051576],
        )
        self.assertFalse(any("optical" in label for label in desktop))

    def test_nominal_ik_and_planning_ignore_workcell_files(self):
        for key in ASSEMBLIES:
            config = nominal_profile(key)
            for arm in config["arms"].values():
                q = np.array([0.24, 1.6, -1.3, 0.63, 0.1, 0.2])
                p, r = fk(q, arm)
                goal = p + [0.008, 0, 0.004]
                dest, residual = solve(q, goal, r, arm)
                self.assertLess(residual, 1e-5)
                samples = path(q, [[0.1, dest]], arm, config["motion"])
                np.testing.assert_allclose(fk(samples[-1], arm)[0], goal, atol=1e-5)
                default = tool_frames(q, arm)
                arm["tool_xyz"] = [0.21, 0.001, -0.007]
                changed = tool_frames(q, arm)
                np.testing.assert_allclose(changed["tcp"][:3, 3], fk(q, arm)[0])
                camera = "gripper_camera_color_frame"
                np.testing.assert_allclose(default[camera], changed[camera])
                wrist = (
                    np.linalg.inv(default["link6"])
                    @ default["gripper_camera_base_link"]
                )
                np.testing.assert_allclose(wrist[:3, 3], [0.089, 0, 0.032], atol=1e-12)
                expected = Rotation.from_euler("y", 12, degrees=True).as_matrix()
                np.testing.assert_allclose(wrist[:3, :3], expected, atol=1e-12)

    def test_gripper_origins_and_scopes(self):
        lo, hi = GRIPPER["motor"]["urdf_range_rad"]
        self.assertEqual([lo, hi], [0, 1.526])
        parallel = finger_tips(GRIPPER["parallel_fingers_motor_rad"])
        np.testing.assert_allclose(
            (parallel["left"] + parallel["right"]) / 2, ARM["nominal_tool_in_link6_m"]
        )
        for spec in GRIPPER["fingers"].values():
            ends = [
                angle * spec["multiplier"] + spec["offset_rad"] for angle in (lo, hi)
            ]
            np.testing.assert_allclose(sorted(ends), spec["range_rad"])
        for g, span_mm in [
            (lo, 1.876166),
            (0.13, 20),
            (0.31, 45.287412),
            (hi, 206.968408),
        ]:
            tips = finger_tips(g)
            self.assertAlmostEqual(
                np.linalg.norm(tips["left"] - tips["right"]) * 1000, span_mm, places=5
            )
        for name in ASSEMBLIES:
            self.assertEqual(nominal_profile(name)["motion"]["grip_max"], 1.526 if name == "desktop" else 0.31)

    def test_compare_fixture_does_not_expect_individual_arm_joints(self):
        model = ASSEMBLIES["desktop"]
        xml = ElementTree.Element("robot", name="01_fx001_slave_a_asm.SLDASM")
        for link, spec in model["frames"].items():
            j = ElementTree.SubElement(xml, "joint", type="fixed", name=link + "_joint")
            ElementTree.SubElement(j, "child", link=link)
            ElementTree.SubElement(j, "parent", link=spec["parent"])
            ElementTree.SubElement(
                j,
                "origin",
                xyz=" ".join(map(str, spec["xyz_m"])),
                rpy=" ".join(map(str, spec["rpy_rad"])),
            )
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "fixture.urdf"
            ElementTree.ElementTree(xml).write(f)
            cfg = nominal_profile("desktop")
            self.assertEqual(compare_urdf(f, cfg)["geometry_differences"], [])
            xml.find("./joint[@name='left_arm_link_joint']/origin").set(
                "xyz", "0 .266 .03"
            )
            ElementTree.ElementTree(xml).write(f)
            self.assertEqual(
                compare_urdf(f, cfg)["geometry_differences"],
                ["left_arm_link xyz differs"],
            )

    def test_fk_matches_chain_for_rotated_installations(self):
        rng = np.random.default_rng(9)
        arm = json.loads((ROOT / "config/wheeled.json").read_text())["arms"]["left"]
        np.testing.assert_allclose(ARM["nominal_tool_in_link6_m"], arm["tool_xyz"])
        for _ in range(25):
            r = Rotation.from_rotvec(rng.normal(size=3))
            p = rng.normal(size=3)
            arm.update(mount([*p, *r.as_quat()]))
            q = rng.uniform(arm["lower"], arm["upper"])
            point, rot = fk(q, arm)
            for axis, origin, angle in zip(ARM["axes"], ARM["origins_m"], q):
                p = p + r.apply(origin)
                r = r * Rotation.from_rotvec(np.asarray(axis) * angle)
            np.testing.assert_allclose(rot, r.as_matrix(), atol=1e-12)
            np.testing.assert_allclose(point, p + r.apply(arm["tool_xyz"]), atol=1e-12)

    def test_rotation_and_limit_differences_stay_separate(self):
        cfg = json.loads((ROOT / "config/desktop.json").read_text())
        xml = ElementTree.Element("robot")

        def coords(items):
            return " ".join(str(v) for v in items)

        for side, arm in cfg["arms"].items():
            for i, name in enumerate(arm["joint_names"]):
                j = ElementTree.SubElement(xml, "joint", name=name, type="revolute")
                ElementTree.SubElement(j, "parent", link=f"{side}{i}")
                ElementTree.SubElement(j, "child", link=f"{side}{i+1}")
                ElementTree.SubElement(j, "origin", xyz=coords(ARM["origins_m"][i]))
                ElementTree.SubElement(j, "axis", xyz=coords(ARM["axes"][i]))
                ElementTree.SubElement(
                    j, "limit", lower=str(arm["lower"][i]), upper=str(arm["upper"][i])
                )
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "local.urdf"
            xml.find("./joint[@name='right_arm_joint1']/axis").set("xyz", "0 0 -1")
            xml.find("./joint[@name='left_arm_joint2']/limit").set("upper", "3.6")
            ElementTree.ElementTree(xml).write(path)
            report = compare_urdf(path, cfg)
            self.assertFalse(report["left"]["geometry_differences"])
            self.assertEqual(len(report["left"]["limit_differences"]), 1)
            self.assertEqual(len(report["right"]["geometry_differences"]), 1)
            self.assertFalse(report["right"]["limit_differences"])
            self.assertEqual(cfg["arms"]["left"]["upper"][1], 3.44)
