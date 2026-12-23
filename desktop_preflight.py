"""Read-only check for a configured desktop pair. No heartbeat or mode switch."""

import argparse
import base64
import io
import json
import re
import socket
import subprocess
import sys
from contextlib import closing
from datetime import datetime
from xml.etree import ElementTree as ET

import numpy as np
from PIL import Image

from box import fk
from robot_sdk.quanta_sdk import SDK
from settings import ROOT, container, profile, verify_model
from workcell import endpoint, geometry

SIDES = ("left", "right")
CAMERAS = ("front", *SIDES)


def assembly_spacing(urdf, scene):
    """Compare the fixed mounting joints against the unmodified vendor assembly."""
    root = ET.parse(urdf).getroot()
    nominal = scene.get("nominal_arms", scene["arms"])
    mounts = []
    for side in SIDES:
        joint = root.find(f"joint[@name='{side}_arm_joint']")
        if (
            joint is None
            or joint.get("type") != "fixed"
            or joint.find("parent") is None
            or joint.find("parent").get("link") != scene["assembly_frame"]
            or joint.find("child") is None
            or joint.find("child").get("link") != side + "_arm_link"
            or joint.find("origin") is None
        ):
            raise ValueError(f"{side} 装配关节或参考系不匹配")
        for attr, key in (("xyz", "mount_xyz"), ("rpy", "base_rpy")):
            expected = np.array(
                [float(x) for x in joint.find("origin").get(attr, "").split()]
            )
            actual = np.asarray(nominal[side][key], float)
            if (
                actual.shape != (3,)
                or expected.shape != (3,)
                or not np.isfinite(expected).all()
                or not np.allclose(actual, expected, atol=1e-7, rtol=0)
            ):
                raise ValueError(f"{side} {key} 与官方 URDF 不一致")
            if attr == "xyz":
                mounts.append(expected)
    return float(np.linalg.norm(mounts[0] - mounts[1]) * 1000)


def requested_views(photos, verbose):
    if verbose:
        return [*CAMERAS, "depth"]
    return list(CAMERAS) if photos else []


def status_report(sdk):
    status = json.loads(
        sdk.call(
            "RobotStatus",
            "GetRobotStatus",
            "xr.sdk.GetRobotStatusReply",
            sdk.message("xr.sdk.GetRobotStatusRequest"),
            timeout=3,
        ).json
    )
    safety, execution = status["safety"], status["execution"]
    return dict(
        estop=safety["emergency_stop_active"],
        faults=safety.get("fault_alerts"),
        components=status.get("health", {}).get("component_health") or {},
        active_errors=status.get("health", {}).get("active_error_codes"),
        occupied=bool(execution["control_owner"]),
        mode=execution["operation_mode"],
        states=[execution.get("arm_state_" + s) for s in SIDES],
    )


def inspect(c, photos, verbose=False):
    if c.get("hostname") and socket.gethostname() != c["hostname"]:
        raise RuntimeError("Desktop hostname mismatch")
    if not verbose:
        if photos:
            topics = c.get("camera_topics", {})
            cameras = {k: topics[k] for k in CAMERAS if topics.get(k)}
            if not cameras:
                raise ValueError("No camera_topics configured")
            data = subprocess.check_output(
                ["docker", "exec", "-i", container(c, "tools"), "bash", "-lc",
                 'source /opt/xr/bot/setup.bash && exec python3 -c "$1"',
                 "photos", (ROOT / "robot_sdk/photos.py").read_text()],
                input=json.dumps(cameras), text=True, timeout=12,
            )
            return {"frames": json.loads(data)}
        with closing(SDK()) as sdk:
            return status_report(sdk)
    with closing(SDK()) as sdk:
        verify_model(sdk, c)
        info = sdk.call("System", "GetStaticInfo", "xr.sdk.RobotStaticInfo")
        if not info.device_sn or info.device_sn != c["device_sn"]:
            raise RuntimeError("Desktop serial mismatch")
        scene = geometry(c) if c.get("desktop_workcell") else None
        spacing = (
            assembly_spacing(ROOT / "config/desktop.local.urdf", scene)
            if scene and scene.get("assembly_source")
            and (ROOT / "config/desktop.local.urdf").is_file()
            else None
        )
        views = requested_views(photos, verbose)
        topics = c.get("camera_topics") or {}
        cmd = [
            "docker",
            "exec",
            "-i",
            container(c, "tools"),
            "bash",
            "-lc",
            'source /opt/xr/bot/setup.bash && exec python3 -c "$1"',
            "desktop-probe",
            (ROOT / "robot_sdk/desktop_sensors.py").read_text(),
        ]
        result = subprocess.run(
            cmd,
            check=False,
            input=json.dumps(
                {
                    "cameras": {k: topics[k] for k in CAMERAS if k in views and topics.get(k)},
                    "depth": "depth" in views,
                    "photos": photos,
                    "serial": info.device_sn,
                    "endpoint": endpoint(c),
                    "mounts": scene["arms"] if scene else None,
                }
            ),
            capture_output=True,
            text=True,
            timeout=18,
        )
        logs = ROOT / "logs"
        logs.mkdir(exist_ok=True)
        (logs / "desktop_probe.log").write_text(result.stderr)
        if result.returncode:
            raise RuntimeError(result.stderr[-1400:])
        report = json.loads(result.stdout)
        report.update(
            version=info.software_version,
            spacing_mm=spacing,
            requested_views=views,
            enabled=c.get("motion_enabled", True),
            arms={},
        )
        for side in SIDES:
            js = sdk.call(
                side.title() + "ArmController",
                "GetJointStates",
                "sensor_msgs.JointState",
            )
            grip = report["joints"][side + "_arm_gripper"]
            if list(js.name) != c["arms"][side]["joint_names"]:
                raise RuntimeError(f"{side} joint order mismatch")
            report["arms"][side] = [list(js.position), grip]
        report.update(status_report(sdk))
    return report


def notices(r):
    """Known vendor reporting mismatch: gripper SDK error with healthy motors."""
    notes = []
    for key in ("left_gripper", "right_gripper"):
        if (
            r["components"].get(key) == "error"
            and r["motors"].get(key) == [0, [0]]
            and r["units"].get(key) == [2, 0]
        ):
            notes.append(
                f"{key} SDK 组件状态 error，底层电机诊断正常，属已知状态上报问题，不作为阻塞"
            )
    for key in r.get("requested_views", (*CAMERAS, "depth")):
        if key not in r["frames"]:
            notes.append(key + " 相机无新鲜帧")
    return notes


def blockers(c, r):
    issues = []
    if r["estop"] is not False or r["faults"] != []:
        issues.append("急停状态或故障告警需核查")
    if r.get("active_errors") != []:
        issues.append("SDK 活动错误码缺失或非空")
    for key in ("left_arm", "right_arm", "left_gripper", "right_gripper"):
        sdk = r["components"].get(key)
        native = r["motors"].get(key)
        unit = r["units"].get(key)
        if native != [0, [0] * (6 if key.endswith("_arm") else 1)] or unit != [2, 0]:
            issues.append(f"{key} 底层电机诊断或组件状态异常、缺失")
        elif sdk != "ok" and not (key.endswith("_gripper") and sdk == "error"):
            issues.append(f"{key} 底层电机诊断正常，SDK 组件状态为 {sdk}，两者不一致")
    if r["occupied"] or r["mode"] != "idle" or r["states"] != ["idle", "idle"]:
        issues.append("控制权或双臂状态不空闲")
    if set(c["controllers"].values()) - r["controllers"].keys():
        issues.append("缺少配置中的控制器")
    if r["controllers"].get(c["controllers"]["safety"]) != "active":
        issues.append("安全控制器未激活或状态未知")
    for side in SIDES:
        arm = c["arms"][side]
        q, grip = r["arms"][side]
        names = arm["joint_names"]
        actual = [r["joints"][n] for n in names]
        if len(names) != 6 or len(q) != 6 or not np.isfinite([*q, grip]).all():
            raise ValueError(f"{side} 含有无效关节或夹爪数据")
        if not np.allclose(
            q, actual,
            rtol=0,
            atol=0.008,
        ):
            issues.append(side + " SDK 与 ROS 反馈不一致")
        low, high = np.asarray([r["limits"][n] for n in names]).T
        if not (
            np.all(low <= arm["lower"])
            and np.all(high >= arm["upper"])
            and np.all(np.array(q) >= arm["lower"])
            and np.all(np.array(q) <= arm["upper"])
        ):
            issues.append(side + " 关节限位或当前角度需核查")
        if not np.allclose(arm["tool_xyz"], r["tool_xyz"], atol=1e-7, rtol=0):
            issues.append(side + " 工具偏移和设备标定不一致")
        if arm["base_xyz"] is None or arm["base_rpy"] is None:
            issues.append(side + " 缺少基座模型参数")
        else:
            p, rot = fk(actual, dict(arm, tool_xyz=[0, 0, 0]))
            flange = np.asarray(r["link6"][side])
            if not (
                np.allclose(p, flange[:3, 3], atol=0.001, rtol=0)
                and np.allclose(rot, flange[:3, :3], atol=0.001, rtol=0)
            ):
                issues.append(side + " 第六轴位姿与 MoveIt 模型不一致")
    if r["service"] is None:
        issues.append("实机 MoveIt /check_state_validity 不可用")
    elif r["service"] is not True:
        issues.append("工位服务未通过，请核对实时画面、反馈和碰撞结果")

    return issues


def save_photos(frames):
    target = ROOT / "runs" / datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    target.mkdir(mode=0o700, parents=True)
    for key in CAMERAS:
        if key in frames:
            raw = base64.b64decode(frames[key], validate=True)
            with Image.open(io.BytesIO(raw), formats=["JPEG"]) as picture:
                picture.load()
            (target / (key + ".jpg")).write_bytes(raw)
    return target


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument(
        "--verbose", action="store_true", help="显示完整反馈、诊断和话题信息"
    )
    parser.add_argument(
        "--photos", action="store_true", help="另存三路相机单帧到本机 runs/"
    )
    args = parser.parse_args()
    c = profile(name="desktop")
    if args.robot:
        print(json.dumps(inspect(c, args.photos, args.verbose), allow_nan=False))
        return 0
    host = c["ssh_alias"]
    if not re.fullmatch("[a-zA-Z0-9][a-zA-Z0-9._-]*", host):
        parser.error("Invalid SSH alias")
    cmd = "cd ~/quanta-codex-control && exec .venv/bin/python desktop_preflight.py --robot"
    if args.verbose:
        cmd += " --verbose"
    if args.photos:
        cmd += " --photos"
    output = subprocess.check_output(
        [
            "ssh",
            "-T",
            "-oBatchMode=yes",
            "-oConnectTimeout=7",
            "-oStrictHostKeyChecking=yes",
            host,
            cmd,
        ],
        stdin=subprocess.DEVNULL,
        timeout=45,
        text=True,
    )
    r = json.loads(output)
    if not args.verbose:
        if args.photos:
            frames = r["frames"]
            if not frames:
                print("未收到照片")
                return 1
            print("现场单帧", save_photos(frames))
            for key in CAMERAS:
                if key not in frames:
                    print("WARNING", key, "无照片")
        else:
            print("模式", r["mode"], "急停", r["estop"], "占用", r["occupied"], "告警", r["faults"])
        return 0
    issues = blockers(c, r)
    print(
        f"{host}  desktop {r['version']}  只读预检  {datetime.now():%Y-%m-%d %H:%M:%S}"
    )
    print(
        f"工作模式 {r['mode']}  双臂 {r['states']}  急停 {r['estop']}  "
        f"占用 {r['occupied']}  全局告警 {r['faults']}"
    )
    print("SDK 组件状态", r["components"], "活动错误码", r["active_errors"])
    print("底层电机诊断 [级别, 各电机错误码]", r["motors"])
    print("运动单元 [状态, 错误数]", r["units"])
    print("SDK 电机状态话题发布者数量", r["motor_publishers"])
    if r.get("spacing_mm") is not None:
        print(f"官方 URDF 标称装配匹配，标称间距 {r['spacing_mm']:.2f} mm")
    for side, (q, grip) in r["arms"].items():
        print(side, "rad", np.round(q, 5).tolist(), "夹爪", round(grip, 5))
    print(
        "可读相机",
        sorted(r["frames"]),
        "安全控制器",
        r["controllers"].get(c["controllers"]["safety"]),
    )
    print("工位综合检查", r["service"])
    print("机器人运动开关", r["enabled"])
    if args.photos:
        print("现场单帧", save_photos(r["frames"]))
    for note in notices(r):
        print("提示", note)
    for issue in issues:
        print("待处理", issue)
    print("本检查不接管控制权，不授权运动。")
    if r["service"] is not True:
        return 3
    return 2 if issues else 0


if __name__ == "__main__":
    sys.exit(main())
