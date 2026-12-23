import json, tempfile, unittest
from unittest.mock import patch
from pathlib import Path
import numpy as np
import settings
from planning import feedback, validate, path
from box import fk, solve
from motion_defaults import actuate


class TestOffline(unittest.TestCase):
    def test_lock(self):
        template = (settings.ROOT / "config/desktop.json").read_text()
        with tempfile.TemporaryDirectory() as d, patch.object(
            settings, "ROOT", Path(d)
        ):
            (Path(d) / "config").mkdir()
            (Path(d) / "config/desktop.json").write_text(template)
            local = Path(d) / "config/desktop.local.json"
            with self.assertRaisesRegex(RuntimeError, "Missing desktop.local"):
                settings.profile(True, "desktop")
            local.write_text("{}")
            with self.assertRaisesRegex(RuntimeError, "motion_enabled"):
                settings.profile(True, "desktop")
            local.write_text('{"hostname":"wrong-host","motion_enabled":true}')
            with patch.object(settings.socket, "gethostname", return_value="desk"):
                with self.assertRaisesRegex(RuntimeError, "Wrong host"):
                    settings.profile(True, "desktop")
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
            [[0.4, [0] * 6]],
            [[0.1, [0] * 5]],
            [[0.1, [float("nan")] * 6]],
        ]:
            with self.assertRaises(ValueError):
                validate(dict(start=[0] * 12, arm=1, parts=[["move", steps]]))

    def test_order(self):
        c = settings.profile()
        with self.assertRaises(ValueError):
            feedback("left_arm", dict(names=c["arms"]["left"]["joint_names"][::-1]), c)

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

    def test_travel_timing(self):
        for travel in (0.08, 0.31, -0.62, 1.526):
            trace = []
            now = [0.0]

            def sleep(dt):
                now[0] += dt

            actuate(trace.append, lambda: None, travel=travel,
                    clock=lambda: now[0], sleep=sleep)
            self.assertAlmostEqual(now[0], 0.1 + 0.4 * max(1, abs(travel) / 0.31))
            self.assertEqual(trace, sorted(trace))
            self.assertEqual(trace[-1], 1.0)

    def test_protocol(self):
        from client import encode

        token = "a" * 24
        line = "0 ready " + json.dumps([0] * 12) + " " + token
        plan = dict(start=[0] * 12, arm=0, name="test", parts=[["open", 0.2]])
        self.assertEqual(json.loads(encode(plan, line))["token"], token)
        for bad in [
            dict(plan, reference_only=True),
            dict(plan, start=[0.1] * 12),
            dict(plan, token=token),
        ]:
            with self.assertRaises(ValueError):
                encode(bad, line)
