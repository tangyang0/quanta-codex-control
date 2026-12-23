"""Compare the fast analytical model against an independently composed URDF chain."""

import json
import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree

import numpy as np
from scipy.spatial.transform import Rotation
from arm_model import ARM, compare_urdf, mount
from box import fk
from settings import ROOT


class ArmModel(unittest.TestCase):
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
