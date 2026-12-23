"""Read-only MoveIt validity service with live feedback and workcell obstacles."""

import fcntl
import json
import math
import os
import sys
import tempfile
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np


def distinct_boxes(boxes):
    """Keep the same occupied volume, omitting solids already inside another."""
    kept = {}
    for name, (center, size) in boxes.items():
        half = np.asarray(size) / 2
        low, high = center - half, center + half
        for other, (pos, dims) in boxes.items():
            if name == other:
                continue
            radius = np.asarray(dims) / 2
            lo, hi = pos - radius, pos + radius
            if np.all(lo <= low) and np.all(hi >= high):
                if np.any(lo < low) or np.any(hi > high) or other in kept:
                    break
        else:
            kept[name] = boxes[name]
    return kept


class Model:
    def __init__(self, xml, workcell):
        from geometry_msgs.msg import Pose
        from moveit.core.planning_scene import PlanningScene
        from moveit.core.robot_model import RobotModel
        from moveit_msgs.msg import CollisionObject
        from shape_msgs.msg import SolidPrimitive

        root = ET.fromstring(xml)
        if root.get("name") != "desktop_robot":
            raise ValueError("Wrong robot")
        if workcell:
            for side in ("left", "right"):
                mount = workcell["arms"][side]
                connector = root.find(f"joint[@name='{side}_arm_connector']/origin")
                connector.set("xyz", " ".join(map(str, mount["mount_xyz"])))
                connector.set("rpy", " ".join(map(str, mount["base_rpy"])))
            xml = ET.tostring(root, encoding="unicode")
        self.feedback = None
        raw = np.array(list(workcell["boxes"].values()), float)
        if not np.isfinite(raw).all() or np.any(raw[:, 1] <= 0):
            raise ValueError("Invalid workcell obstacle")
        boxes = distinct_boxes(workcell["boxes"])
        self.limits = {
            j.get("name"): tuple(
                float(j.find("limit").get(k)) for k in ("lower", "upper")
            )
            for j in root.findall("joint")
            if j.get("type") != "fixed" and j.find("mimic") is None
        }
        srdf = "/opt/xr/bot/desktop_moveit_config/share/desktop_moveit_config/config/desktop_robot.srdf"
        with tempfile.NamedTemporaryFile("w", suffix=".urdf") as f:
            f.write(xml)
            f.flush()
            self.robot = RobotModel(f.name, srdf)
        self.scene = PlanningScene(self.robot)
        if workcell:
            for name, (pos, size) in boxes.items():
                box = CollisionObject()
                box.id = name
                box.header.frame_id = self.robot.model_frame
                box.pose.orientation.w = 1.0
                shape = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size)
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = pos
                pose.orientation.w = 1.0
                box.primitives = [shape]
                box.primitive_poses = [pose]
                box.operation = CollisionObject.ADD
                self.scene.apply_collision_object(box)
            if {
                o.id for o in self.scene.planning_scene_message.world.collision_objects
            } != set(boxes):
                raise RuntimeError("Missing scene objects")

    def on_joints(self, msg):
        self.feedback = msg

    def fresh(self, q):
        msg = self.feedback
        if (
            msg is None
            or len(msg.name) != len(self.limits)
            or set(msg.name) != self.limits.keys()
        ):
            return False
        now = time.time()
        if not (
            -0.1 <= now - (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
            < 0.2
        ):
            return False
        if len(msg.position) != len(msg.name) or not np.isfinite(msg.position).all():
            return False
        return all(
            abs(q[n] - v) <= 0.008
            for n, v in zip(msg.name, msg.position)
            if n.startswith("master_")
        )

    def workcell(self, req, res):
        from moveit.core.robot_state import RobotState

        res.valid = False
        state = req.robot_state
        js = state.joint_state
        if (
            req.group_name
            or state.is_diff
            or state.attached_collision_objects
            or state.multi_dof_joint_state.joint_names
            or req.constraints != type(req.constraints)()
            or len(js.name) != len(self.limits)
            or len(js.position) != len(self.limits)
            or set(js.name) != self.limits.keys()
        ):
            return res
        q = dict(zip(js.name, js.position))
        # Closed feedback observed down to -0.0020981 rad on this station.
        # Map only measured near-zero undershoot to the closed mesh pose.
        if self.feedback is not None:
            live = dict(zip(self.feedback.name, self.feedback.position))
            for key in ("left_arm_gripper", "right_arm_gripper"):
                # One encoder step (0.00038147 rad) can separate two
                # consecutive measurements of the same closed jaws.
                observed = live.get(key, math.inf)
                if (
                    -0.00210 <= q[key] < 0
                    and -0.00210 <= observed <= 0.0002
                    and abs(q[key] - observed) <= 0.000382
                ):
                    q[key] = 0.0
        if any(
            not math.isfinite(q[n]) or not lo <= q[n] <= hi
            for n, (lo, hi) in self.limits.items()
        ):
            return res
        try:
            if not self.fresh(q):
                return res
            s = RobotState(self.robot)
            s.set_to_default_values()
            s.joint_positions = q
            s.update()
            res.valid = bool(self.scene.is_state_valid(s, "", False))
        except (RuntimeError, ValueError, TypeError) as error:
            print(error, flush=True)
        return res


def main():
    import rclpy
    from moveit_msgs.srv import GetStateValidity
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String

    path = Path("/tmp/quanta_desktop_model.pid")
    with path.open("a+") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        lock.truncate(0)
        lock.write(str(os.getpid()))
        lock.flush()
        rclpy.init()
        node = rclpy.create_node("quanta_desktop_model_only")
        current = []

        def update(msg):
            if current:
                if msg.data != current[0]:
                    raise RuntimeError("Robot description changed")
                return
            if sys.argv[2] in dict(node.get_service_names_and_types()):
                raise RuntimeError("Duplicate model service")
            model = Model(msg.data, json.loads(sys.argv[1]))
            node.create_subscription(
                JointState, "/joint_states", model.on_joints, qos_profile_sensor_data
            )
            node.create_service(GetStateValidity, sys.argv[2], model.workcell)
            current.append(msg.data)
            print("Ready", sys.argv[2], flush=True)

        node.create_subscription(
            String,
            "/planning_robot_description",
            update,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
            lock.truncate(0)


if __name__ == "__main__":
    main()
