import json
import unittest
from io import StringIO
from unittest.mock import patch

import numpy as np

import desktop_preflight as dp
from box import fk


class DesktopPreflight(unittest.TestCase):
    def setUp(self):
        self.c = json.loads((dp.ROOT / "config/desktop.json").read_text())
        self.report = {
            "arms": {},
            "joints": {},
            "limits": {},
            "link6": {},
            "tool_xyz": self.c["arms"]["left"]["tool_xyz"],
            "enabled": True,
            "service": True,
            "mode": "idle",
            "estop": False,
            "occupied": False,
            "states": ["idle", "idle"],
            "faults": [],
            "active_errors": [],
            "components": {},
            "motors": {},
            "units": {},
            "frames": dict.fromkeys([*dp.CAMERAS, "depth"], 42),
            "controllers": dict.fromkeys(self.c["controllers"].values(), "inactive"),
        }
        self.report["controllers"][self.c["controllers"]["safety"]] = "active"
        for side, arm in self.c["arms"].items():
            for key, count in [(side + "_arm", 6), (side + "_gripper", 1)]:
                self.report["components"][key] = "ok"
                self.report["motors"][key] = [0, [0] * count]
                self.report["units"][key] = [2, 0]
            arm.update(base_xyz=[0, 0, 0], base_rpy=[0, 0, 0])
            self.report["arms"][side] = [[0] * 6, 0.0]
            self.report["joints"].update(dict.fromkeys(arm["joint_names"], 0.0))
            self.report["joints"][side + "_arm_gripper"] = 0.0
            self.report["limits"].update(
                zip(arm["joint_names"], zip(arm["lower"], arm["upper"]))
            )
            p, rot = fk([0] * 6, dict(arm, tool_xyz=[0, 0, 0]))
            self.report["link6"][side] = np.column_stack([rot, p])

    def test_assembly_matches_without_measuring(self):
        scene = {"assembly_frame": "slave_base_link", "arms": {}}
        xml = "<robot>"
        for side, y in (("left", 0.29), ("right", -0.29)):
            scene["arms"][side] = {"mount_xyz": [0, y, 0.03], "base_rpy": [0, 0, 0]}
            xml += f'<joint name="{side}_arm_joint" type="fixed"><parent link="slave_base_link"/><child link="{side}_arm_link"/><origin xyz="0 {y} 0.03" rpy="0 0 0"/></joint>'
        xml += "</robot>"
        self.assertAlmostEqual(dp.assembly_spacing(StringIO(xml), scene), 580.0)
        # The URDF describes mounting hardware, not the fitted optical frame.
        calibrated = scene | {"nominal_arms": scene["arms"], "arms": {
            k: v | {"base_rpy": [0.01, 0.02, 0.03]} for k, v in scene["arms"].items()
        }}
        self.assertAlmostEqual(dp.assembly_spacing(StringIO(xml), calibrated), 580.0)
        for bad in (
            xml.replace("0.29", "0.5"),
            xml.replace("0.03", "0.1455"),
            xml.replace("slave_base_link", "base_link"),
            xml.replace("0.29", "nan"),
        ):
            with self.assertRaises(ValueError):
                dp.assembly_spacing(StringIO(bad), scene)

    def test_conflicting_gripper_health(self):
        self.report["components"]["right_gripper"] = "error"
        self.assertEqual(dp.blockers(self.c, self.report), [])
        self.assertIn("right_gripper", dp.notices(self.report)[0])
        self.report["components"]["left_arm"] = "error"
        self.assertIn("left_arm", dp.blockers(self.c, self.report)[0])
        self.report["components"]["left_arm"] = "ok"
        self.report["components"]["right_gripper"] = "ok"
        self.report["motors"]["right_gripper"] = [0, [1]]
        self.assertTrue(dp.blockers(self.c, self.report))
        self.report["motors"]["right_gripper"] = [0, [0]]
        self.report["units"]["right_gripper"] = [3, 1]
        self.assertTrue(dp.blockers(self.c, self.report))

    def test_conditions(self):
        self.assertEqual(dp.blockers(self.c, self.report), [])
        for key, value in [
            ("estop", True),
            ("estop", None),
            ("faults", ["fault"]),
            ("occupied", True),
            ("mode", "sdk"),
            ("service", None),
            ("service", False),
            ("controllers", {}),
            ("tool_xyz", [0, 0, 0]),
        ]:
            with self.subTest(key=key, value=value):
                self.assertTrue(dp.blockers(self.c, self.report | {key: value}))

    def test_separate_vision_from_joint_trial(self):
        cfg = self.c
        report = self.report | {"frames": {}, "enabled": False}
        self.assertEqual(dp.blockers(cfg, report), [])
        self.assertTrue(dp.blockers(cfg, report | {"service": False}))

    def test_mismatch(self):
        self.report["joints"]["left_arm_joint1"] = 0.1
        self.assertTrue(dp.blockers(self.c, self.report))

    def test_optional_camera_and_operator_settings(self):
        report = self.report | {"frames": {}}
        self.assertFalse(dp.blockers(self.c | {"hostname": "operator"}, report))
        self.assertIn("front 相机无新鲜帧", dp.notices(report))

    def test_only_requested_views_are_reported(self):
        for photos, verbose, expected in (
            (False, False, []),
            (True, False, ["front", "left", "right"]),
            (False, True, ["front", "left", "right", "depth"]),
            (True, True, ["front", "left", "right", "depth"]),
        ):
            views = dp.requested_views(photos, verbose)
            self.assertEqual(views, expected)
            report = self.report | {"frames": {}, "requested_views": views}
            self.assertEqual(dp.notices(report), [f"{k} 相机无新鲜帧" for k in expected])

    def test_photos_without_sdk_model_or_calibration(self):
        cfg = self.c | {"camera_topics": {"front": "/image"}, "desktop_workcell": True}
        with patch.object(dp, "SDK") as sdk, patch.object(dp, "geometry") as geo, \
             patch.object(dp, "container", return_value="tools"), \
             patch.object(dp.subprocess, "check_output", return_value='{"front":"sample"}') as capture:
            self.assertEqual(dp.inspect(cfg, True), {"frames": {"front": "sample"}})
            sdk.assert_not_called()
            geo.assert_not_called()
            self.assertEqual(json.loads(capture.call_args.kwargs["input"]), {"front": "/image"})

    def test_plain_status_needs_only_status(self):
        with patch.object(dp,"SDK") as sdk, patch.object(dp,"geometry") as geo:
            sdk.return_value.call.return_value.json = json.dumps({
                "safety": {"emergency_stop_active": False},
                "execution": {"control_owner": "", "operation_mode": "idle"},
            })
            self.assertEqual(dp.inspect(self.c, False)["mode"], "idle")
            self.assertEqual(sdk.return_value.call.call_count, 1)
            geo.assert_not_called()

    def test_host_before_sdk(self):
        with patch.object(dp, "SDK") as sdk, self.assertRaises(RuntimeError):
            dp.inspect(self.c | {"hostname": "not-this-machine"}, False)
        sdk.assert_not_called()

    def test_nonfinite_feedback(self):
        self.report["arms"]["left"][0][0] = float("nan")
        with self.assertRaises(ValueError):
            dp.blockers(self.c, self.report)


if __name__ == "__main__":
    unittest.main()
