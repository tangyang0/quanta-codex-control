"""Return only seven-segment intensity samples from the configured scale ROI."""

import json
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


def sample(msg):
    image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if image is None or image.shape != (720, 1280, 3):
        raise ValueError("Unknown front image")
    _, g, r = cv2.split(image[524:562, 556:661].astype(np.int16))
    mask = (g - r > 38) & (g > 112)
    if np.median(g[5:31, 7:29]) > 100:
        raise ValueError("Display moved or occluded")

    def lit(x, y):
        return int(mask[y - 524 - 1 : y - 524 + 2, x - 556 - 1 : x - 556 + 2].sum())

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

    def receive(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not -0.1 <= time.time() - stamp < 0.8 or (
            data and stamp - data[-1][0] < 0.05
        ):
            return
        data.append((stamp, sample(msg)))

    node.create_subscription(
        CompressedImage,
        "/camera_head_front/color/image_raw/compressed",
        receive,
        qos_profile_sensor_data,
    )
    end = time.monotonic() + 6
    try:
        while len(data) < 24 and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.15)
        if len(data) != 24:
            raise RuntimeError("Insufficient fresh frames")
        print(json.dumps([s for _, s in data]))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
