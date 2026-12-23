"""Geometry for corresponding points and depth crops selected by the caller."""

import base64
import numpy as np


def on_plane(camera, uv, z_m):
    """Intersect one pixel or an array of pixels with a known horizontal plane."""
    rays = camera.rays(uv)
    if np.any(np.abs(rays[..., 2]) < 1e-12):
        raise ValueError("Ray parallel to plane")
    depth = (z_m - camera.origin[2]) / rays[..., 2]
    if np.any(depth <= 0):
        raise ValueError("Plane behind camera")
    return camera.origin + depth[..., None] * rays


def triangulate(views):
    """Least-squares intersection of base-frame rays. Return xyz and per-view pixel errors."""
    views = list(views)
    if len(views) < 2:
        raise ValueError("Need the same point in at least two views")
    rays = np.array([cam.rays(uv) for cam, uv in views])
    directions = rays / np.linalg.norm(rays, axis=1, keepdims=True)
    normals = np.eye(3) - directions[:, :, None] * directions[:, None, :]
    origins = np.array([cam.origin for cam, _ in views])
    rhs = (normals @ origins[..., None]).ravel()
    xyz, _, rank, _ = np.linalg.lstsq(normals.reshape(-1, 3), rhs, rcond=None)
    if rank < 3 or np.any(np.sum((xyz - origins) * directions, axis=1) <= 0):
        raise ValueError("No forward intersection, use another viewpoint")
    errors = [float(np.linalg.norm(cam.project(xyz) - uv)) for cam, uv in views]
    return xyz, errors


def ros_depth(image):
    """Decode a saved ROS depth image including row padding, returning metres."""
    dtype, scale = {"16UC1": ("u2", 0.001), "32FC1": ("f4", 1.0)}[image["encoding"]]
    dt = np.dtype((">" if image.get("is_bigendian") else "<") + dtype)
    raw = image["data"]
    if isinstance(raw, str):
        raw = base64.b64decode(raw)
    h, w = image["height"], image["width"]
    values = np.ndarray(
        (h, w),
        dtype=dt,
        buffer=raw,
        strides=(image.get("step", w * dt.itemsize), dt.itemsize),
    )
    return values.astype(float) * scale


def depth_points(depth_m, depth_camera, color_camera, roi):
    """Reproject depth into a color ROI (left, top, right, bottom). Return base-frame XYZ."""
    depth_m = np.asarray(depth_m, float)
    y, x = np.where(np.isfinite(depth_m) & (depth_m > 0))
    points = depth_camera.origin + depth_camera.rays(np.c_[x, y]) * depth_m[y, x, None]
    points = points[((points - color_camera.origin) @ color_camera.rotation)[:, 2] > 0]
    u, v = color_camera.project(points).T
    left, top, right, bottom = roi
    return points[(u >= left) & (u < right) & (v >= top) & (v < bottom)]
