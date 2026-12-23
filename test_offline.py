import json, tempfile, unittest
from unittest.mock import patch
from pathlib import Path
import numpy as np
import settings
from planning import feedback, validate, path
from box import fk, solve
from motion_defaults import actuate


class TestOffline(unittest.TestCase):
    def test_optional_overrides(self):
        template = (settings.ROOT / "config/desktop.json").read_text()
        with tempfile.TemporaryDirectory() as d, patch.object(
            settings, "ROOT", Path(d)
        ):
            (Path(d) / "config").mkdir()
            (Path(d) / "config/desktop.json").write_text(template)
            local = Path(d) / "config/desktop.local.json"
            self.assertEqual(settings.profile(True, "desktop")["profile"], "desktop")
            local.write_text(
                '{"motion_enabled":true,"motion":{"tcp_mps":0.2},'
                '"scene_verified":false,"geometry_verified":false}'
            )
            c = settings.profile(True, "desktop")
            self.assertEqual(c["motion"]["tcp_mps"], 0.2)
            self.assertEqual(c["motion"]["joint_rad_s"], 1.12)

    def test_commands(self):
        for steps in [
            float("nan"),
            0.32,
            [],
            [[0, [0] * 6]],
            [[0.1, [0] * 5]],
            [[0.1, [float("nan")] * 6]],
        ]:
            with self.assertRaises(ValueError):
                validate(dict(start=[0] * 12, arm=1, parts=[["move", steps]]))

    def test_joint_subscription_ignores_device_clock_and_bad_frames(self):
        import threading
        from types import SimpleNamespace
        from robot_sdk.native_feedback import Feedback

        topic = "/left_arm/joint_states"
        stream = Feedback.__new__(Feedback)
        stream.condition = threading.Condition()
        stream.samples = {}
        stream.error = None
        stream.closed = True
        frames = [dict(topic=topic, stamp=0, positions=[1.] * 6),
                  dict(topic=topic, positions=[float("nan")] * 6),
                  dict(topic=topic, positions=[])]
        stream.process = SimpleNamespace(stdout=map(json.dumps, frames))
        stream.receive()
        self.assertEqual(stream.read(topic)["positions"], [1.] * 6)
        stream.samples[topic] = (frames[0], -1.)
        with self.assertRaisesRegex(RuntimeError, "No feedback"):
            stream.read(topic)

    def test_order(self):
        c = settings.profile()
        names = c["arms"]["left"]["joint_names"][::-1]
        q, _ = feedback("left_arm", dict(names=names, positions=list(range(6))), c)
        np.testing.assert_array_equal(q, np.arange(6)[::-1])

    def test_limits(self):
        q = np.array([0.0, 1.0, -1.0, 0.0, 0.0, 0.0])
        with self.assertRaises(RuntimeError):
            path(q, [[0.15, q + 0.1]], dict(lower=[-2] * 6, upper=[1] * 6))

    def test_ik(self):
        q = np.array([0.0, 1.0, -1.0, 0.0, 0.0, 0.0])
        goal = fk(q)
        _, e = solve(q + 0.01, *goal)
        self.assertLess(e, 1e-5)

    def test_grip(self):
        trace = []
        t = [0.0]

        def sleep(x):
            t[0] += x

        actuate(trace.append, lambda: None, clock=lambda: t[0], sleep=sleep)
        self.assertAlmostEqual(t[0], 0.5)
        self.assertEqual(trace[-1], 1.0)
        self.assertEqual(trace, sorted(trace))

    def test_protocol(self):
        from client import encode

        token = "a" * 24
        line = "0 ready " + json.dumps([0] * 12) + " " + token
        plan = dict(start=[0] * 12, arm=0, name="test", parts=[["open", 0.2]])
        self.assertEqual(json.loads(encode(plan, line))["token"], token)
