import json
import unittest
from copy import deepcopy
from decimal import Decimal
from pathlib import Path
from unittest.mock import patch

import numpy as np

import workcell
from client import encode
from desktop_scale import DIGITS, decode
from desktop_trial import trial_plan, lift_plan
from planning import validate


class ClearanceTest(unittest.TestCase):
    def test_remove_only_fully_contained_obstacles(self):
        from robot_sdk.model_service import distinct_boxes

        table = [[0.38, 0, -0.038], [1.55, 1.6, 0.1]]
        floor = [[0.44, 0.27, 0.006], [0.255, 0.2, 0.012]]
        lip = [[0.44, 0.27, 0.0061], [0.255, 0.2, 0.012]]
        scene = dict(floor=floor, table=table, duplicate=table, lip=lip)
        self.assertEqual(distinct_boxes(scene), dict(table=table, lip=lip))
        self.assertEqual(distinct_boxes(dict(floor=floor)), dict(floor=floor))

    def test_rotated_finger_refines_but_preserves_margin(self):
        from robot_sdk.model_service import Model
        from box import rot
        from unittest.mock import Mock

        m = Model.__new__(Model)
        m.obstacles = np.array([[[0, 0, -0.038], [1, 1, 0.1]]])
        key = "left_arm_gripper_left_link"
        half = np.array([0.01, 0.01, 0.01])
        m.envelopes = {key: (np.zeros(3), half)}
        m.finger_boxes = {key: (np.zeros((1, 3)), half[None])}
        m.finger_vertices = {key: np.array([[-.01,0,-.01],[.01,0,.01],[0,.01,0]])}
        transform = np.eye(4)
        transform[:3,:3] = rot("y", np.pi/4)
        state = Mock()
        state.get_global_link_transform.return_value = transform
        for height, allowed in ((.028, True), (.026, False), (.010, False)):
            transform[2,3] = height
            self.assertEqual(m.clear(state), allowed)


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
            p=grip(c,self.q,side,1.526)
            with self.assertRaises(ValueError):
                validate(p,c)
            p["name"]="desktop_opening"
            validate(p,c)
            for change in (dict(parts=p["parts"]*2),dict(parts=[["set_gripper",1.527]]),dict(parts=[["set_gripper",-0.1]])):
                with self.assertRaises(ValueError):
                    validate(p | change,c)
            with self.assertRaises(ValueError):
                validate(p,self.c)

    def test_open_only(self):
        c = self.c | dict(desktop_workcell=True)
        plan = trial_plan(c, self.q, "full-open")
        validate(plan, c)
        with self.assertRaises(ValueError):
            validate(plan, self.c)
        for change in (dict(arm=0), dict(parts=[["open", 1.53]]),
                       dict(name="ordinary"), dict(parts=plan["parts"] * 2)):
            with self.assertRaises(ValueError):
                validate(plan | change, c)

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
        with self.assertRaises(ValueError):
            encode(plan | {"start": [0.2]*12}, line)

    def test_nominal_desktop_assembly(self):
        cfg = deepcopy(self.c)
        cfg.update(device_sn="fixture")
        fixture = {"device_sn": "fixture", "arms": {}}
        for side, y in (("left", 0.290), ("right", -0.290)):
            arm = {"base_xyz": [0.0, y, 0.1455], "base_rpy": [0.0, 0.0, 0.0]}
            cfg["arms"][side].update(arm)
            fixture["arms"][side] = arm | {"mount_xyz": [0.0, y, 0.030]}
        with patch.object(Path, "read_text", return_value=json.dumps(fixture)):
            self.assertEqual(workcell.geometry(cfg), fixture)
            with self.assertRaises(ValueError):
                workcell.geometry(cfg | {"device_sn": "other"})
            cfg["arms"]["left"]["base_xyz"] = [0.0, 0.29, 0.03]
            with self.assertRaises(RuntimeError):
                workcell.geometry(cfg)

    def test_no_preview_fallback(self):
        self.assertEqual(workcell.endpoint(self.c), "/check_state_validity")
        with patch.object(Path, "read_bytes", return_value=b"a"):
            service = workcell.endpoint(self.c | {"desktop_workcell": True})
        self.assertNotIn("preview", service)
        with patch.object(Path, "read_bytes", return_value=b"b"):
            self.assertNotEqual(
                service, workcell.endpoint(self.c | {"desktop_workcell": True})
            )
        with self.assertRaises(ValueError):
            workcell.audit(self.c, self.q, [])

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
        with self.assertRaises(ValueError):
            decode(long_read)
        unstable = frames("  2000")
        unstable[-8:] = frames("  2001")[-8:]
        for bad in [
            unstable,
            frames("      "),
            np.zeros((3, 6, 7)),
            np.full((24, 6, 7), 2),
        ]:
            with self.assertRaises(ValueError):
                decode(bad)
