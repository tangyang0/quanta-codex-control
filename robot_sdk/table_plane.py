"""Estimate the green work surface in the color camera frame. No robot commands."""

import json
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from tf2_ros import Buffer, TransformListener


def sample():
    rclpy.init()
    node = rclpy.create_node("quanta_table_measure")
    tf = Buffer()
    listener = TransformListener(tf, node)
    info = {}
    depth = []
    color = []
    for k in ("depth", "color"):
        node.create_subscription(
            CameraInfo,
            f"/camera_head_front/{k}/camera_info",
            lambda m, key=k: info.update({key: m}),
            qos_profile_sensor_data,
        )
    node.create_subscription(
        Image,
        "/camera_head_front/depth/image_raw",
        depth.append,
        qos_profile_sensor_data,
    )
    node.create_subscription(
        CompressedImage,
        "/camera_head_front/color/image_raw/compressed",
        color.append,
        qos_profile_sensor_data,
    )
    try:
        deadline = time.monotonic() + 8
        while len(depth) < 30 or not color or len(info) != 2:
            if time.monotonic() > deadline:
                raise TimeoutError("Camera unavailable")
            rclpy.spin_once(node, timeout_sec=0.1)
        tfm = tf.lookup_transform(
            info["color"].header.frame_id,
            info["depth"].header.frame_id,
            rclpy.time.Time(),
        ).transform
        q = tfm.rotation
        t = tfm.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        a = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
        rot = np.eye(3) + 2 * w * a + 2 * a @ a
        rgb = cv2.imdecode(np.frombuffer(color[-1].data, np.uint8), cv2.IMREAD_COLOR)
        if (
            depth[-1].encoding != "16UC1"
            or depth[-1].is_bigendian
            or any(info["depth"].d)
        ):
            raise ValueError("Expected rectified 16UC1")
        data = np.array(
            [
                np.frombuffer(m.data, "<u2").reshape(m.height, m.width)
                for m in depth[-30:]
            ]
        )
        return info, rot, np.array([t.x, t.y, t.z]), rgb, data
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.shutdown()


def estimate(info, rot, t, rgb, data):
    d = np.median(data, axis=0) * 0.001
    v, u = np.where((d > 0.35) & (d < 1.3))
    pts = (
        np.column_stack([u, v, np.ones_like(v)])
        @ np.linalg.inv(info["depth"].k.reshape(3, 3)).T
    ) * d[v, u, None]
    pts = pts @ rot.T + t
    rgbk = info["color"].k.reshape(3, 3)
    pixels = cv2.projectPoints(
        pts, np.zeros(3), np.zeros(3), rgbk, np.asarray(info["color"].d)
    )[0][:, 0, :]
    b, g, r = cv2.split(rgb.astype(np.int16))
    mask = cv2.erode(
        ((g - r > 24) & (b - r > 12) & (g > b)).astype(np.uint8),
        np.ones((13, 13), np.uint8),
    )
    x, y = np.rint(pixels).astype(int).T
    inside = (x >= 0) & (x < rgb.shape[1]) & (y >= 0) & (y < rgb.shape[0])
    points = pts[inside][mask[y[inside], x[inside]] == 1]
    if len(points) < 500:
        raise ValueError("Too few visible green points")
    train, hold = points[::2], points[1::2]
    fit = train
    for tol in (0.03, 0.015, 0.01, 0.008):
        origin = fit.mean(axis=0)
        n = np.linalg.svd(fit - origin, full_matrices=False)[2][-1]
        if n[2] > 0:
            n = -n
        fit = train[np.abs((train - origin) @ n) < tol]
        if len(fit) < 0.65 * len(train):
            raise ValueError("Inconsistent plane")
    err = np.abs((hold - origin) @ n) * 1000
    return {
        "frame": info["color"].header.frame_id,
        "normal": n.tolist(),
        "offset_m": float(-origin @ n),
        "held_out_points": len(err),
        "median_mm": float(np.median(err)),
        "p95_mm": float(np.percentile(err, 95)),
        "intrinsic": rgbk.tolist(),
        "distortion": list(info["color"].d),
        "verified": False,
    }


if __name__ == "__main__":
    print(json.dumps(estimate(*sample()), allow_nan=False))
