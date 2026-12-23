import json
import unittest
import numpy as np
from settings import ROOT
from box import fk
from manipulation.particle import paced_step, tip_depths
from planning import path, trim_path, trim_progress


class ParticleTest(unittest.TestCase):
    def setUp(self):
        self.arm = json.loads((ROOT / "config/desktop.json").read_text())["arms"]["left"]
        self.arm.update(base_xyz=[0., .29, .1455], base_rpy=[0.]*3)
        self.q = np.zeros(6)
        self.fingers = json.loads((ROOT/"config/gripper.json").read_text())["fingers"]

    def test_paced(self):
        goal = [0., 1.4, -1.4, 0.9, 0., 0.]
        step = paced_step(self.q, goal, self.arm, .13)
        self.assertEqual(step[0], .13)
        step = paced_step(self.q, goal, self.arm, .13, joint_rate=.42)
        curve = path(self.q, [step], self.arm)
        self.assertLessEqual(np.max(abs(np.diff(curve, axis=0))) * 200, .42001)
        self.assertIsNone(paced_step(self.q, self.q, self.arm, .13))

    def test_two_tips(self):
        offset = fk(self.q, dict(self.arm, tool_xyz=[0.]*3))[0]*1000
        points = np.repeat([[217, 10, -7], [217, -10, -12]], 8, axis=0) + offset
        np.testing.assert_allclose(tip_depths(self.q, .13, self.arm, points, self.fingers), [3, -2])
        self.assertTrue(np.isnan(tip_depths(self.q, .13, self.arm, points[:8], self.fingers)[1]))

    def test_fine_descent_does_not_reset_to_measured_height(self):
        # Synthetic version of the measured joint lag. The previous target
        # is lower than the actual TCP, but higher than the next target.
        q = np.array([0., 2.115, -1.817, 1.248, 0., 0.])
        held = q + [.0006, .0013, .004, -.008, 0, -.00014]
        goal = q + [-.00016, .00017, .00698, -.00715, 0, -.00016]
        curve, bridge = trim_path(q, [[.004, goal]], self.arm, None, held)
        np.testing.assert_allclose(bridge[0], q)
        np.testing.assert_allclose(bridge[-1], held)
        np.testing.assert_allclose(curve[0], held)
        np.testing.assert_allclose(curve[-1], goal)
        self.assertGreater(fk(q, self.arm)[0][2] - fk(held, self.arm)[0][2], .0014)
        heights = [fk(v, self.arm)[0][2] for v in curve]
        self.assertLessEqual(max(np.diff(heights)), 1e-9)

        opposite = q + [-.00038, -.00575, .00192, 0, 0, 0]
        requested, actual, ok = trim_progress(q, goal, opposite, self.arm)
        self.assertLess(requested, -.0017)
        self.assertGreater(actual, .0016)
        self.assertFalse(ok)
        self.assertTrue(trim_progress(q, goal, goal, self.arm)[2])

    def test_trim_does_not_command_a_reversal_from_a_lower_setpoint(self):
        held = self.q.copy()
        held[3] = .006
        with self.assertRaisesRegex(ValueError, "reverse"):
            trim_path(self.q, [[.004, held / 2]], self.arm, None, held)
