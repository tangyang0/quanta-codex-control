import json
import unittest
import numpy as np
from settings import ROOT
from box import fk
from manipulation.particle import paced_step, tip_depths
from planning import path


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
