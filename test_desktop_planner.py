import unittest
from unittest.mock import patch
import numpy as np
from settings import profile
from desktop_planner import verify
from vendor_path import prepare, require_spacing


class PlannerTests(unittest.TestCase):
    def test_rejections(self):
        state = dict(a=0., b=0.)
        goal = dict(a=1., b=0.)
        result = dict(names=["b", "a"], code=1,
                      points=[[0,0,0],[1,0,.5],[2,0,1]])
        verify(result, state, goal)
        for change in (dict(code=-1), dict(names=["a","a"]),
                       dict(points=[[0,0,0],[1,.1,.5],[2,0,1]]),
                       dict(points=[[0,0,0],[1,0,.8]]),
                       dict(points=[[0,0,0],[1,0,float("nan")]]),
                       dict(points=[[0,0,0],[0,0,1]])):
            with self.assertRaises(ValueError):
                verify(result | change, state, goal)

    @patch("vendor_path.subprocess.check_output")
    def test_spacing(self, read):
        read.return_value = b"""<robot>
        <joint name="left_arm_connector"><origin xyz="0 0.5 0"/></joint>
        <joint name="right_arm_connector"><origin xyz="0 -0.5 0"/></joint></robot>"""
        with self.assertRaisesRegex(RuntimeError, "spacing"):
            require_spacing({"containers":{"planner":"mock"}})

    @patch("vendor_path.require_spacing")
    @patch("vendor_path.query")
    def test_blocks(self, query, check):
        c = profile(name="desktop")
        names = c["arms"]["right"]["joint_names"]
        targets = [[v,0,0,0,0,0] for v in (0,.04,.06)]
        query.return_value = [
            dict(names=names, points=[[0,*a],[1,*b]])
            for a,b in zip(targets, targets[1:])]
        groups = [[(.1, [.02,0,0,0,0,0]),(.1,targets[1])],[(.1,targets[2])]]
        a,b = prepare(c, np.zeros(12), "right", groups)
        check.assert_called_once()
        query.assert_called_once()
        np.testing.assert_allclose(a[-1,1:], b[0,1:], atol=1e-8)
        np.testing.assert_allclose(b[-1,7:], targets[-1], atol=1e-8)
        self.assertTrue(np.all(a[:,1:7] == 0))

class SessionTests(unittest.TestCase):
    @patch("vendor_path.select.select", return_value=([1], [], []))
    @patch("vendor_path.subprocess.Popen")
    def test_new_request_every_time(self, spawn, ready):
        from vendor_path import PlannerSession
        cfg = profile(name="desktop")
        cfg["containers"]["planner"] = "mock"
        session = PlannerSession(cfg)
        child = spawn.return_value
        child.stdout.readline.side_effect = ['[{"code":1}]', '[{"code":-1}]', '[]']
        for code in (1,-1):
            self.assertEqual(session.query([0]*12, [[.1]*12])[0]["code"],code)
        with self.assertRaises(RuntimeError):
            session.query([0]*12, [[.1]*12])
        self.assertEqual(ready.call_count,3)
        spawn.assert_called_once()
        session.close()
        child.stdin.close.assert_called_once()
