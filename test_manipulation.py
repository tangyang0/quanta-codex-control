import json
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from manipulation import Pose
from manipulation.grasp import pick_sites, rim_grasp, vertical_pick
from manipulation.grasp_check import assess_gap
from manipulation.pour import pivot_path
from manipulation.transport import carry, joint_steps
from examples.weigh.preview import preview
from examples.weigh import workflow
from planning import validate


class Manipulation(unittest.TestCase):
    def test_edge_and_contact_offset(self):
        rot = Rotation.from_euler("z", 90, degrees=True).as_matrix()
        pose = rim_grasp(
            [0, 0, 0.4], [0.2, 0, 0.4], rot, fraction=0.25, contact_in_tool=[0.02, 0, 0]
        )
        np.testing.assert_allclose(pose.xyz, [0.05, -0.02, 0.4])
        np.testing.assert_allclose(
            pose.to_base([0.02, 0, 0]), [0.05, 0, 0.4], atol=1e-12
        )
        a, contact, lift = vertical_pick(pose, approach_m=0.04, test_lift_m=0.01)
        self.assertIs(contact, pose)
        self.assertGreater(a.xyz[2], lift.xyz[2])
        points = pick_sites(pose, [0, 2, 0], [0.001, -0.002])
        np.testing.assert_allclose([p.xyz[1] for p in points], [-0.019, -0.022])

    def test_gap_evidence_is_not_grasp_success(self):
        limits = dict(empty=0.002, noise=0.003, max_drift=0.01)
        for g, lifted, expected in [
            (None, None, "unknown"),
            (0.01, np.nan, "unknown"),
            (0.003, None, "empty"),
            (0.04, None, "contact"),
            (0.04, 0.003, "lost_contact"),
            (0.04, 0.02, "shifted"),
            (0.04, 0.039, "retained"),
        ]:
            self.assertEqual(assess_gap(g, lifted, **limits), expected)

    def test_carried_height_and_shortest_turn(self):
        a, b = (
            Pose(
                [i * 0.2, 0, 0.3 + i * 0.02],
                Rotation.from_euler("z", z, degrees=True).as_matrix(),
            )
            for i, z in enumerate([175, -175])
        )
        poses = carry(a, b, clearance_z=0.5, samples=4)
        self.assertTrue(all(p.xyz[2] == 0.5 for p in poses[:-1]))
        self.assertAlmostEqual(poses[2].rotation[0, 0], -1)
        np.testing.assert_allclose(poses[-1].xyz, b.xyz)

    def test_opposite_grasps_both_lift_held_edge(self):
        for direction in ([0.18, 0, 0], [0, -0.17, 0], [-0.15, 0, 0], [0.07, 0.13, 0]):
            start = Pose([0.3, 0.22, 0.8], Rotation.from_euler("y", 0.7).as_matrix())
            held = start.xyz + [0.01, 0.01, 0.02]
            free = held + direction
            arc = pivot_path(
                start,
                free,
                [0.5, 0.5, 0.65],
                held_edge=held,
                clearance_m=0.04,
                angle_deg=90,
                samples=12,
            )
            for pose in arc:
                np.testing.assert_allclose(
                    pose.to_base(start.to_tool(free)), [0.5, 0.5, 0.69]
                )
            self.assertAlmostEqual(
                arc[-1].to_base(start.to_tool(held))[2],
                0.69 + np.linalg.norm(direction),
            )

    def test_desktop_uses_supplied_transform(self):
        config = json.loads((Path(__file__).parent / "config/desktop.json").read_text())
        arm = config["arms"]["right"]
        arm.update(base_xyz=[0.1, -0.2, 0.51], base_rpy=[0, 0, 0.3])
        start = [0] * 6 + [0.4, 1.7, -1.3, 0.5, 0.1, 0.4]
        pose = Pose.from_joints(start[6:], arm)
        dest = pose.shifted([0.006, 0, 0.002])
        plan = workflow.move_box(
            config, start, dest, clearance_z=dest.xyz[2] + 0.003, speed=0.08, samples=3
        )
        self.assertEqual(plan["profile"], "desktop")
        self.assertEqual(plan["arm"], 1)
        validate(plan, config)
        actual = Pose.from_joints(plan["parts"][0][1][-1][1], arm)
        np.testing.assert_allclose(actual.xyz, dest.xyz, atol=1e-5)
        with self.assertRaisesRegex(ValueError, "IK failed at waypoint 0"):
            joint_steps(start[6:], arm, [dest.shifted([10, 0, 0])], 0.08)

    def test_composed_offline_example(self):
        result = preview()
        self.assertEqual(
            [r["picks"] for r in result["historical_decisions"]], [16, 2, 0]
        )
        self.assertTrue(all(n > 0 for n in result["planned_samples"].values()))
        self.assertLess(result["simulated_max_edge_error_mm"], 2)
