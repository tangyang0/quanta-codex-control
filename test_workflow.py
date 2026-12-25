"""Offline integration tests. Temporary robot directory with no live transport."""

import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
import settings
from planning import path
from box import fk

# Exercise the production CLI, server loop, message types, tracking and heartbeat.
# Use an in-memory gRPC transport and replace Docker at the process boundary.
SIM = """
import json, os, runpy, subprocess
from pathlib import Path
from unittest.mock import Mock
from robot_sdk import quanta_sdk as q
from robot_sdk import native_feedback as nf
import settings
import grpc
grpc.insecure_channel = lambda *a,**k: Mock()
events=Path('calls.log')
pos={'left_arm':[0,.01,-.02,0,0,0],'right_arm':[0,.01,-.02,0,0,0],
     'left_gripper':[.10], 'right_gripper':[.10]}
def record(*a):
    with events.open('a') as f:print(*a,file=f)
def call(self,service,method,output,request=None,timeout=None):
    if method=='GetPosition':
        record('SDK getter error')
        raise grpc.RpcError('gripper query Error')
    if method=='GetModelType':return self.message(output,model_type=int(os.getenv('MODEL','3')))
    if method=='GetRobotStatus':
        state=dict(safety=dict(emergency_stop_active=os.getenv('ESTOP')=='1'),
                   execution=dict(control_owner='',operation_mode='sdk'),
                   health=dict(left_gripper='Error'))
        return self.message(output,json=json.dumps(state))
    if method=='HeartBeat':return self.message(output,success=True)
    if method in ('SetJointPositions','SetPosition'):
        side='left' if service.startswith('Left') else 'right'
        if method=='SetPosition':
            record(method,side,request.position)
            if os.getenv('REFUSE')=='1':
                return self.message(output,is_success=False,error_code=1,error_message='refused')
            pos[side+'_gripper']=[request.position]
        else:
            record(method,side,request.positions[0])
            pos[side+'_arm']=list(request.positions)
            if 'J4_SCALE' in os.environ:
                record('j4', request.positions[3])
                pos[side+'_arm'][3] *= float(os.environ['J4_SCALE'])
    elif method not in ('SetWorkMode','SetManipulatorControlMode'):
        raise AssertionError(method)
    return self.message(output,is_success=True)
q.SDK.call=call
class Worker:
    def __init__(self):
        settings.container(settings.profile(), 'sdk')
        self.references=0
    def read(self,topic,wait=0):
        key=topic.split('/')[1]
        if key == os.getenv('MISSING_STREAM'):
            raise RuntimeError('missing ' + key)
        if key.endswith('gripper') and os.getenv('LOG_ERROR')=='1' and wait<1:
            raise RuntimeError('optional telemetry error')
        names=[key+'_joint'+str(i+1) for i in range(len(pos[key]))]
        return dict(names=names,positions=pos[key],velocities=[float('nan')])
    def close(self):pass
nf.Feedback=Worker
def output(cmd,**kwargs):
    if cmd[1]=='ps':return 'desk-sdk_server-1\\ndesk-tools-1\\n'
    if 'list_controllers' in cmd[-1]:
        return '\\n'.join(x+'_controller active' for x in
           ['left_arm_joint','right_arm_joint','left_gripper','right_gripper','safety']
           if x != os.getenv('INACTIVE'))
    if 'service list' in cmd[-1]:return '/check_state_validity\\n'
    raise AssertionError(cmd)
def check(cmd,**kw):
    assert 'check' in cmd and json.loads(kw['input'])['positions']
    data=json.loads(kw['input'])
    assert 'grips' not in data and 'endpoint' not in data
    assert '/check_state_validity' in cmd[-1]
    if 'J4_SCALE' in os.environ:
        record('audited_j4', data['positions'][0][3], data['positions'][-1][3])
    if 'AUDIT' in os.environ:
        Path(os.environ['AUDIT']).write_text(json.dumps(data['positions']))
    record('MoveIt')
    if os.getenv('COLLISION')=='1':raise RuntimeError('collision')
if os.getenv("TEST_WEIGH"):
    import motion_audit
    class Audit:
        def __init__(self, cfg): pass
        def check(self, start, positions):
            assert len(positions) > 2
            record('checked', len(positions))
        def close(self): pass
    motion_audit.SessionAudit = Audit
subprocess.check_output=output
subprocess.run=check
subprocess.Popen=Mock(side_effect=AssertionError('no processes'))
runpy.run_path('entry.py',run_name='__main__')
"""


class Workflow(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        for f in [
            "settings.py",
            "experience.py",
            "experience_context.py",
            "client.py",
            "motion_defaults.py",
            "planning.py",
            "box.py",
            "check_path.py",
            "desktop_trial.py",
            "motion_audit.py",
        ]:
            shutil.copy(settings.ROOT / f, self.root)
        shutil.copytree(
            settings.ROOT / "robot_sdk",
            self.root / "robot_sdk",
            ignore=shutil.ignore_patterns("__pycache__"),
        )
        (self.root / "config").mkdir()
        for name in ("wheeled", "desktop"):
            shutil.copy(settings.ROOT / f"config/{name}.json", self.root / "config")
        (self.root / "config/desktop.local.json").write_text('{"motion_enabled":true}')
        (self.root / "server.py").write_text(SIM)

    def invoke(self, *args, stdin="", doctor=False, profile="desktop", **env):
        if doctor:
            cmd = ["server.py", "--robot", "--profile", profile]
            entry = "doctor.py"
        else:
            cmd = ["client.py", "--local", "--profile", profile, "--live"]
            entry = "server.py"
        shutil.copy(settings.ROOT / entry, self.root / "entry.py")
        r = subprocess.run(
            [sys.executable, *cmd, *args],
            cwd=self.root,
            input=stdin,
            env=dict(HOME=str(self.root), PATH="", OPENBLAS_NUM_THREADS="1", **env),
            text=True,
            capture_output=True,
            timeout=12,
        )
        calls = self.root / "calls.log"
        return r, calls.read_text() if calls.exists() else ""

    def test_single_grip_does_not_require_opposite_telemetry(self):
        for profile, model in (("wheeled", "2"), ("desktop", "3")):
            with self.subTest(profile=profile):
                (self.root / f"config/{profile}.local.json").write_text('{"motion_enabled":true}')
                r, calls = self.invoke("--grip", "left", "0.2", profile=profile,
                                       MODEL=model, MISSING_STREAM="right_gripper")
                self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
                self.assertIn(" end grip", r.stdout)
                self.assertNotIn("SetPosition right", calls)

    def test_required_gripper_feedback_not_optional(self):
        r, calls = self.invoke("--grip", "right", "0.2", MISSING_STREAM="right_gripper")
        self.assertNotEqual(r.returncode, 0)
        self.assertNotIn("SetPosition", calls)

    def test_unused_gripper_controller_does_not_block_one_hand(self):
        for profile, model in (("desktop", "3"), ("wheeled", "2")):
            with self.subTest(profile=profile):
                (self.root / f"config/{profile}.local.json").write_text(
                    '{"motion_enabled":true}'
                )
                r, _ = self.invoke("--grip", "left", "0.2", profile=profile,
                                   MODEL=model, INACTIVE="right_gripper")
                self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
                self.assertNotIn("Refreshing SDK", r.stdout)
                self.assertIn(" end grip", r.stdout)

    def test_jog_does_not_command_the_gripper(self):
        self.use_workcell()
        r, calls = self.invoke("--jog-deg", "right", "1", "1", INACTIVE="right_gripper")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertIn("MoveIt", calls)
        self.assertNotIn("SetPosition ", calls)

    def test_relevant_controllers_still_required(self):
        for controller in ("left_gripper", "safety", "right_arm_joint"):
            with self.subTest(controller=controller):
                r, calls = self.invoke("--grip", "left", "0.2", INACTIVE=controller)
                self.assertNotEqual(r.returncode, 0)
                self.assertIn(controller + "_controller", r.stderr)
                self.assertNotIn("SetPosition", calls)

    def test_switching_hands_checks_the_new_controller(self):
        for side in ("left", "right"):
            plan = dict(
                name=side,
                profile="desktop",
                arm=int(side == "right"),
                start=[0, .01, -.02, 0, 0, 0] * 2,
                parts=[["open", .2]],
            )
            (self.root / f"{side}.json").write_text(json.dumps(plan))
        r, calls = self.invoke(stdin="left.json\nright.json\n", INACTIVE="right_gripper")
        self.assertIn(" end left", r.stdout)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("right_gripper_controller", r.stderr)
        self.assertNotIn("SetPosition right", calls)

    def test_homing_requires_both_gripper_controllers(self):
        (self.root / "config/wheeled.local.json").write_text('{"motion_enabled":true}')
        plan = dict(
            name="finish", profile="wheeled", arm=0,
            start=[0, .01, -.02, 0, 0, 0] * 2,
            parts=[["close", .01], ["home", 0]],
        )
        (self.root / "finish.json").write_text(json.dumps(plan))
        r, calls = self.invoke("--plan", "finish.json", profile="wheeled", MODEL="2",
                               INACTIVE="right_gripper")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("right_gripper_controller", r.stderr)
        self.assertNotIn("SetPosition", calls)

    def test_workcell_grip_does_not_need_opposite_telemetry(self):
        self.use_workcell()
        r, calls = self.invoke("--grip", "left", "0.2", MISSING_STREAM="right_gripper")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("SetPosition left", calls)
        self.assertNotIn("MoveIt", calls)

    def test_first_diagnostic_needs_no_camera_or_homing(self):
        (self.root / "config/desktop.local.json").unlink()
        r, calls = self.invoke(doctor=True)
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertIn("WARNING SDK left_gripper: Error", r.stdout)
        self.assertIn("left_gripper [0.1]", r.stdout)
        self.assertIn("Found /check_state_validity", r.stdout)
        self.assertFalse(calls)

    def test_gripper_uses_ros_and_sdk_write_only(self):
        (self.root / "config/desktop.local.json").write_text(
            '{"motion_enabled":true,"motion":{"tcp_mps":null}}'
        )
        r, calls = self.invoke("--grip", "left", "0.2")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertEqual(r.stdout.count("WARNING SDK left_gripper: Error"), 1)
        self.assertIn(" end grip", r.stdout)
        self.assertIn("SetPosition left 0.2", calls)
        self.assertNotIn("getter", calls)
        self.assertNotIn("SetJointPositions", calls)

    def test_wheeled_legacy_profile_no_home_dependency(self):
        config = self.root / "config"
        old = json.loads((config / "wheeled.json").read_text())
        old.update(motion_enabled=True, scene_verified=False, geometry_verified=False)
        old["containers"]["client"] = ""
        (config / "wheeled.local.json").write_text(json.dumps(old))
        plan = dict(
            name="open",
            profile="wheeled",
            arm=1,
            start=[0, 0.01, -0.02, 0, 0, 0] * 2,
            parts=[["open", 0.2]],
        )
        (self.root / "plan.json").write_text(json.dumps(plan))
        r, calls = self.invoke("--plan", "plan.json", profile="wheeled", MODEL="2")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertIn(" end open", r.stdout)
        self.assertIn("SetPosition right 0.2", calls)

    def test_unrelated_arm_settings_do_not_gate_jog(self):
        (self.root / "config/desktop.local.json").write_text(
            '{"motion_enabled":true,"arms":{"left":{"tool_xyz":null,"lower":null}}}'
        )
        r, calls = self.invoke("--jog-deg", "right", "1", "-2")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertIn(" end jog", r.stdout)
        self.assertNotIn("SetJointPositions left", calls)

    def test_active_arm_limits_remain_effective(self):
        (self.root / "config/desktop.local.json").write_text(
            '{"motion_enabled":true,"arms":{"right":{"upper":[0.01,3,0,1,1,1]}}}'
        )
        r, calls = self.invoke("--jog-deg", "right", "1", "2")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("joint limits", r.stderr)
        self.assertNotIn("SetJointPositions", calls)

    def test_optional_telemetry_does_not_end_jog(self):
        r, calls = self.invoke("--jog-deg", "right", "1", "2", LOG_ERROR="1")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertIn("WARNING gripper telemetry: optional telemetry error", r.stdout)
        self.assertIn(" end jog", r.stdout)
        self.assertIn("MoveIt", calls)
        self.assertNotIn("SetPosition ", calls)
        q = [
            float(line.split()[-1])
            for line in calls.splitlines()
            if "SetJointPositions right" in line
        ]
        self.assertAlmostEqual(max(q), np.deg2rad(2), places=5)
        self.assertAlmostEqual(q[-1], 0, places=5)

    def test_inferred_scene_in_live_receipt(self):
        obs = dict(layout=[[1, 2], [3, 4], [5, 6]], containers="three", calibration="v1")
        result, _ = self.invoke("--task-description", "铝颗粒称量", "--observation",
                                json.dumps(obs), "--grip", "left", "0.2")
        self.assertEqual(result.returncode, 0, result.stderr)
        case = json.loads(next((self.root / "runs/experience").glob("*.json")).read_text())
        self.assertEqual(case["task"], "weigh")
        self.assertTrue(case["setup"].startswith("setup-"))
        self.assertTrue(case["scene"].startswith("scene-"))
        self.assertNotIn("device", case)

    def test_live_receipt_and_lookup(self):
        cfg = self.root / "config/desktop.local.json"
        cfg.write_text(json.dumps(dict(device_id="202", setup="workcell", scene="a")))
        for _ in range(2):
            result, _ = self.invoke("--task", "sort", "--grip", "left", "0.2")
            self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn('"exact_count": 1', result.stdout)
        cases = [json.loads(p.read_text()) for p in (self.root / "runs/experience").glob("*.json")]
        self.assertEqual(len(cases), 2)
        for c in cases:
            self.assertNotIn("device", c)
            self.assertEqual((c["profile"], c["task"], c["outcome"]), ("desktop", "sort", "completed"))
            self.assertTrue(c["facts"]["gaps"])

    def test_desktop_turn_uses_one_audit_and_one_playback(self):
        for rel in ("weigh203.py", "config/weigh203.json"):
            shutil.copy(settings.ROOT / rel, self.root / rel)
        (self.root / "config/desktop.local.json").write_text('{"weigh_policy":"desktop"}')
        q = [0, .01, -.02, 0, 0, 0]
        parts = [[name, [[.04, [x, *q[1:]]]]] for name, x in
                 (("tilt25", .01), ("tilt55", .02), ("tilt75", .03))]
        plan = dict(profile="desktop", name="pour", task="weigh", arm=1, start=q*2, parts=parts)
        (self.root / "turn.json").write_text(json.dumps(plan))
        r, calls = self.invoke(stdin="turn.json\nexit\n", TEST_WEIGH="1")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertEqual(calls.count("checked "), 1)
        self.assertEqual(r.stdout.count(" action "), 1)
        self.assertEqual(r.stdout.count(" tcp_speed "), 1)
        self.assertIn("SetJointPositions right", calls)
        self.assertNotIn("SetPosition ", calls)

    def test_refusal_keeps_interactive_session(self):
        (self.root / "p.json").write_text(
            json.dumps(
                dict(
                    profile="desktop",
                    arm=0,
                    name="load",
                    start=[0, 0.01, -0.02, 0, 0, 0] * 2,
                    parts=[
                        ["close", 0.01],
                        ["lift", [[0.05, [0.01, 0.01, -0.02, 0, 0, 0]]]],
                    ],
                )
            )
        )
        r, calls = self.invoke(stdin="p.json\nexit\n", REFUSE="1")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertIn("WARNING Left close SDK refused", r.stdout)
        self.assertIn("incomplete load", r.stdout)
        self.assertEqual(r.stdout.count(" ready "), 2)
        self.assertNotIn(" end load", r.stdout)
        self.assertIn('"outcome": "partial"', r.stdout)
        self.assertNotIn("SetJointPositions", calls)

    def use_workcell(self):
        config = self.root / "config"
        (config / "desktop.local.json").write_text(
            json.dumps(dict(motion_enabled=True, desktop_workcell=True))
        )
        # Legacy flags must have no effect, even without a scene file.

    def test_desktop_standard_grip(self):
        self.use_workcell()
        r, calls = self.invoke("--grip", "right", "0.2")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertNotIn("MoveIt", calls)
        self.assertIn("SetPosition right", calls)
        self.assertNotIn("SDK getter", calls)

    def write_trim(self, name, angle, pinch=False):
        self.use_workcell()
        config = self.root / "config/desktop.local.json"
        c = json.loads(config.read_text())
        c["arms"] = {"left": {"base_xyz": [0, .29, .1455], "base_rpy": [0, 0, 0]}}
        config.write_text(json.dumps(c))
        parts = [["trim", [[.01, [0, .01, -.02, angle, 0, 0]]]]]
        if pinch:
            parts.append(["pinch", 0.0])
        plan = dict(name=name, profile="desktop", arm=0,
                    start=[0, .01, -.02, 0, 0, 0] * 2, parts=parts)
        (self.root / (name + ".json")).write_text(json.dumps(plan))

    def test_trim_uses_same_path_as_ordinary_motion(self):
        self.write_trim("down", .005)
        path = self.root / "down.json"
        plan = json.loads(path.read_text())
        for label in ("trim", "air_probe", "move"):
            plan["parts"][0][0] = label
            path.write_text(json.dumps(plan))
            r, calls = self.invoke("--plan", path.name, J4_SCALE="0.4")
            self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
            self.assertIn(" end down", r.stdout)
            audit = [l.split() for l in calls.splitlines() if l.startswith("audited_j4 ")]
            self.assertAlmostEqual(float(audit[-1][1]), 0.)
            # The wheel script keeps the first row per five-decimal key.
            self.assertEqual(round(float(audit[-1][2]), 5), .005)
            sent = [float(l.split()[1]) for l in calls.splitlines() if l.startswith("j4 ")]
            self.assertAlmostEqual(sent[-1], .005)

    def test_live_start_checked_on_robot(self):
        self.write_trim("down", .005)
        path = self.root / "down.json"
        plan = json.loads(path.read_text())
        plan["start"][3] = .1
        path.write_text(json.dumps(plan))
        r, calls = self.invoke("--plan", path.name)
        self.assertIn("Arm position differs", r.stderr)
        self.assertNotIn("SetJointPositions", calls)

    def test_live_without_local_approval_file(self):
        (self.root / "config/desktop.local.json").unlink()
        r, calls = self.invoke("--grip", "left", "0.2")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertIn("SetPosition left 0.2", calls)

    def test_desktop_open_uses_live_start(self):
        self.use_workcell()
        r, calls = self.invoke("--full-open")
        self.assertEqual(r.returncode, 0, r.stderr + r.stdout)
        self.assertIn(" end inspect_right_full_open", r.stdout)
        self.assertIn("SetPosition right 1.526", calls)
        self.assertNotIn("SetJointPositions", calls)

    def test_identical_moveit_samples(self):
        self.use_workcell()
        for profile in ("wheeled", "desktop"):
            r, _ = self.invoke("--jog-deg", "right", "1", "2",
                               profile=profile, AUDIT=profile, MODEL="unavailable")
            self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual((self.root / "desktop").read_text(),
                         (self.root / "wheeled").read_text())

    def test_desktop_moveit_collision(self):
        self.use_workcell()
        r, calls = self.invoke("--jog-deg", "right", "1", "2", COLLISION="1")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("MoveIt", calls)
        self.assertNotIn("SetJointPositions", calls)

    def test_rejected_path(self):
        r, calls = self.invoke("--jog-deg", "right", "1", "2", COLLISION="1")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("collision", r.stderr)
        self.assertNotIn("SetJointPositions", calls)

    def test_emergency_stop(self):
        r, calls = self.invoke("--grip", "right", "0.2", ESTOP="1")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("Emergency stop", r.stderr)
        self.assertFalse(calls)

    def test_base_transform_does_not_affect_joint_timing(self):
        with patch.object(settings, "ROOT", self.root):
            c = settings.profile(True, "desktop")
        a = c["arms"]["right"]
        q = np.array([0.0, 0.5, -1.0, 0.0, 0.0, 0.0])
        with self.assertRaises(ValueError):
            fk(q, a)
        steps = [[0.10, q + [0.1, 0, 0, 0, 0, 0]]]
        before = path(q, steps, a, c["motion"])
        a.update(base_xyz=[2.0, -1.0, 5.0], base_rpy=[0.0, 0.3, -1.0])
        np.testing.assert_allclose(before, path(q, steps, a, c["motion"]))

    def test_ambiguous_container(self):
        with patch.object(
            subprocess, "check_output", return_value="a-tools-1\nb-tools-1\n"
        ):
            with self.assertRaisesRegex(RuntimeError, "containers.tools"):
                settings.container({"profile": "desktop", "containers": {}}, "tools")
