import unittest
import json
from pathlib import Path
from unittest.mock import Mock
import numpy as np
from settings import verify_model
from planning import validate, path
from box import fk, solve


def template(name):
    # Installation-specific calibration must not alter tests of the defaults.
    return json.loads((Path(__file__).parent / f"config/{name}.json").read_text())


class Profiles(unittest.TestCase):
    def test_shared_limits(self):
        w, d = template("wheeled"), template("desktop")
        for key in ("tcp_mps", "joint_rad_s", "joint_rad_s2", "mode9"):
            self.assertEqual(w["motion"][key], d["motion"][key])
        for side in ("left", "right"):
            for key in ("lower", "upper"):
                self.assertEqual(w["arms"][side][key], d["arms"][side][key])

    def test_identity(self):
        sdk = Mock()
        for name, number in (("desktop", 3), ("wheeled", 2)):
            sdk.call.return_value.model_type = number
            self.assertEqual(verify_model(sdk, template(name)), number)
            with self.assertRaises(RuntimeError):
                verify_model(sdk, template("wheeled" if number == 3 else "desktop"))

    def test_cross_device(self):
        plan = dict(arm=0, start=[0] * 12, parts=[["open", 0.2]], profile="desktop")
        validate(plan, template("desktop"))
        with self.assertRaises(ValueError):
            validate(plan, template("wheeled"))
        plan["parts"] = [["home", 0]]
        c = template("desktop")
        validate(plan, c)
        c["motion"]["mode9"] = False
        with self.assertRaises(ValueError):
            validate(plan, c)

    def test_pose(self):
        q = np.array([0.0, 1.0, -1.0, 0.0, 0.0, 0.0])
        c = template("desktop")
        a = c["arms"]["left"]
        with self.assertRaises(ValueError):
            fk(q, a)
        a.update(base_xyz=[0.1, 0.2, 0.0], base_rpy=[0, 0, 1.0])
        _, error = solve(q + 0.01, *fk(q, a), a)
        self.assertLess(error, 1e-5)
        p = path(q, [[0.25, q + [0.1, 0, 0, 0, 0, 0]]], a, c["motion"])
        self.assertLessEqual(
            np.abs(np.diff(p, axis=0)).max() * 200, c["motion"]["joint_rad_s"] + 1e-5
        )
        self.assertLessEqual(
            np.abs(np.diff(p, n=2, axis=0)).max() * 200**2, c["motion"]["joint_rad_s2"]
        )
        b = template("wheeled")["arms"]
        np.testing.assert_allclose(
            fk(q, b["left"])[0] - fk(q, b["right"])[0], [0, 0.532, 0]
        )
