"""Read-only MoveIt validity service with measured joint positions and workcell obstacles."""

import fcntl
import json
import os
import sys
import tempfile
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
        raw = np.array(list(workcell["boxes"].values()), float)
        if not np.isfinite(raw).all() or np.any(raw[:, 1] <= 0):
            raise ValueError("Invalid workcell obstacle")
        boxes = distinct_boxes(workcell["boxes"])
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

    def workcell(self, req, res):
        from moveit.core.robot_state import RobotState

        res.valid = False
        js = req.robot_state.joint_state
        q = dict(zip(js.name, js.position))
        for key in ("left_arm_gripper", "right_arm_gripper"):
            # Small negative readings at the closed stop represent the closed mesh.
            if -0.00210 <= q.get(key, 0.0) < 0:
                q[key] = 0.0
        try:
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
    from rclpy.qos import DurabilityPolicy, QoSProfile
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
