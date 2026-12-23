"""Collect one current JPEG per requested ROS topic. No SDK or MoveIt."""
import base64
import json
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


def main():
    topics = json.load(sys.stdin)
    frames = {}

    def receive(key, msg):
        stamp = msg.header.stamp
        if not -0.1 <= time.time() - (stamp.sec + stamp.nanosec * 1e-9) < 1:
            return
        raw = bytes(msg.data).rstrip(b"\x00")
        if raw.startswith(b"\xff\xd8") and raw.endswith(b"\xff\xd9"):
            frames[key] = base64.b64encode(raw).decode()

    rclpy.init()
    node = rclpy.create_node("quanta_photos")
    try:
        for key, topic in topics.items():
            node.create_subscription(
                CompressedImage, topic, lambda msg, k=key: receive(k, msg),
                qos_profile_sensor_data,
            )
        deadline = time.monotonic() + 5
        while len(frames) < len(topics) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(json.dumps(frames))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
