import json
import shlex
import unittest
from decimal import Decimal
from pathlib import Path
from unittest.mock import patch

import numpy as np

from client import encode
from desktop_scale import DIGITS, decode
from desktop_trial import trial_plan, lift_plan
from planning import validate


class TrialTest(unittest.TestCase):
    def setUp(self):
        self.c = json.loads((Path(__file__).parent / "config/desktop.json").read_text())
        self.c["arms"]["right"].update(base_xyz=[0, 0, 0.1155], base_rpy=[0] * 3)
        self.c["motion"].update(tcp_mps=0.005, joint_rad_s=0.025, joint_rad_s2=0.1)
        self.q = [0.0] * 6 + [0.0, 0.01, -0.025, 0.08, 0.0, 0.0]

    def test_desktop_opening(self):
        from client import grip
        c=self.c | dict(desktop_workcell=True)
        for side in ("left","right"):
            p = grip(c, self.q, side, 1.526)
            validate(p, c)
            validate(p | dict(name="batch", parts=p["parts"] * 2), c)
            for bad in (1.527, -0.1):
                with self.assertRaises(ValueError):
                    validate(grip(c, self.q, side, bad), c)
            validate(p, self.c)

    def test_trials_and_standard_plan(self):
        for key in ("first-grip", "trial-close", "first-lift"):
            validate(trial_plan(self.c, self.q, key), self.c)
        from client import grip
        validate(grip(self.c, self.q, "left", 0.2), self.c)

    def test_joint_plan_independent_of_gripper_settings(self):
        from client import jog
        self.c["motion"].pop("grip_max")
        validate(jog(self.c, self.q, "right", 1, 1.0), self.c)

    def test_once_from_ready(self):
        plan, curve = lift_plan(self.c, self.q)
        self.assertGreater(len(curve), 190)
        line = "0 ready " + json.dumps(self.q) + " " + "b" * 24
        encoded = json.loads(encode(plan, line))
        self.assertEqual(encoded["start"], self.q)
        self.assertEqual(encoded["token"], "b" * 24)

    def test_scale(self):
        enc = {digit: [int(i) * 8 for i in bits] for bits, digit in DIGITS.items()}

        def frames(text):
            return np.array([[enc[i] for i in text]] * 24)

        self.assertEqual(decode(frames("   000")), Decimal("0.00"))
        self.assertEqual(decode(frames(" -0123")), Decimal("-1.23"))
        self.assertEqual(decode(frames("  2000")), Decimal("20.00"))
        long_read = np.tile(frames("  2000"), (3, 1, 1))
        self.assertEqual(decode(long_read), Decimal("20.00"))
        long_read[-24:] = frames("  2001")
        self.assertEqual(decode(long_read), Decimal("20.00"))
        long_read[-24:] = frames("  2003")
        with self.assertRaises(ValueError):
            decode(long_read)
        unstable = frames("  2000")
        unstable[-8:] = frames("  2003")[-8:]
        for bad in [
            unstable,
            frames("      "),
            np.zeros((3, 6, 7)),
            np.full((24, 6, 7), 2),
        ]:
            with self.assertRaises(ValueError):
                decode(bad)

    def test_retry_only_after_inconclusive_scale(self):
        import desktop_scale
        cfg = {"ssh_alias": "desk", "containers": {"tools": "tools"}}
        with patch.object(desktop_scale, "profile", return_value=cfg), \
                patch.object(desktop_scale.subprocess, "check_output", return_value="[]") as call, \
                patch.object(desktop_scale, "decode", side_effect=[ValueError("Unstable"), Decimal("19.42")]), \
                patch("builtins.print") as output:
            desktop_scale.main()
        self.assertEqual(call.call_count, 2)
        self.assertTrue(call.call_args.args[0][-1].endswith(" 72"))
        self.assertIn("19.42", output.call_args.args[0])

    def test_scale_uses_configured_container_and_front_topic(self):
        import desktop_scale

        cfg = {
            "ssh_alias": "desk",
            "containers": {"tools": "other-tools-1"},
            "camera_topics": {"front": "/desk/camera/compressed"},
            "scale_offset_px": [-46, -14],
        }
        with patch.object(desktop_scale, "profile", return_value=cfg), \
                patch.object(desktop_scale.subprocess, "check_output", return_value="[]") as call, \
                patch.object(desktop_scale, "decode", return_value=Decimal(0)), \
                patch("builtins.print"):
            desktop_scale.main()
        self.assertEqual(call.call_count, 1)
        argv = shlex.split(call.call_args.args[0][-1])
        self.assertIn("other-tools-1", argv)
        self.assertEqual(argv[-3:], ["-46", "-14", "/desk/camera/compressed"])
