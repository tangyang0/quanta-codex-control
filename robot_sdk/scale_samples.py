"""Return only seven-segment intensity samples from the configured scale ROI."""

import json
import time
import sys

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


def sample(msg, offset=(0, 0)):
    image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("Unknown front image")
    if image.shape[:2] != (720, 1280):
        image = cv2.resize(image, (1280, 720))
    dx, dy = offset
    crop = image[524+dy:562+dy, 556+dx:661+dx]
    if crop.shape[:2] != (38, 105):
        raise ValueError("Scale outside frame")
    _, g, r = cv2.split(crop.astype(np.int16))
    mask = (g - r > 38) & (g > 112)
    if np.median(g[5:31, 7:29]) > 100:
        raise ValueError("Display moved or occluded")

    def lit(x, y):
        i, j = y - 524, x - 556
        if y in (535, 546):
            # Vertical bars can be split across adjacent pixels by LED multiplexing.
            count = mask[i-3:i+4, j-3:j+4].sum()
            return min(9, int(count // 2))
        return int(mask[i-1:i+2, j-1:j+2].sum())

    return [
        [
            lit(x + dx, y)
            for dx, y in [
                (1, 529),
                (5, 535),
                (4, 546),
                (-1, 551),
                (-6, 546),
                (-5, 535),
                (0, 541),
            ]
        ]
        for x in (569, 585, 601, 617, 633, 649)
    ]


def main():
    rclpy.init()
    node = rclpy.create_node("quanta_display_observer")
    data = []
    offset = tuple(map(int, sys.argv[1:3])) or (0, 0)
    topic = sys.argv[3] if len(sys.argv) > 3 else "/camera_head_front/color/image_raw/compressed"

    count = int(sys.argv[4]) if len(sys.argv) > 4 else 24

    def receive(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not -0.1 <= time.time() - stamp < 0.8 or (
            data and stamp - data[-1][0] < 0.02
        ):
            return
        data.append((stamp, sample(msg, offset)))

    node.create_subscription(
        CompressedImage,
        topic,
        receive,
        qos_profile_sensor_data,
    )
    end = time.monotonic() + 6
    try:
        while len(data) < count and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.15)
        if len(data) != count:
            raise RuntimeError("Insufficient fresh frames")
        print(json.dumps([s for _, s in data]))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
