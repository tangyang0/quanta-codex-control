"""Optical +Z depth, pixels (u, v), metre coordinates and camera-to-base poses."""

from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation


def transform(xyz, xyzw):
    """ROS translation and quaternion, child coordinates to parent coordinates."""
    T = np.eye(4)
    T[:3, :3] = Rotation.from_quat(xyzw).as_matrix()
    T[:3, 3] = xyz
    return T


def fit_extrinsics(camera_xyz, base_xyz):
    """Rigid least-squares fit to corresponding 3D landmarks. Return T and RMS m."""
    a, b = (np.asarray(p, float) for p in (camera_xyz, base_xyz))
    if a.shape != b.shape or a.ndim != 2 or a.shape[1] != 3:
        raise ValueError("Expected matching N x 3 landmarks in metres")
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    cross = (a - ca).T @ (b - cb)
    if len(a) < 3 or np.linalg.matrix_rank(cross) < 2:
        raise ValueError("Need three non-collinear landmark pairs")
    u, _, vt = np.linalg.svd(cross)
    rot = vt.T @ np.diag([1, 1, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
    T = np.eye(4)
    T[:3, :3] = rot
    T[:3, 3] = cb - rot @ ca
    errors = a @ rot.T + T[:3, 3] - b
    return T, float(np.sqrt(np.mean(np.sum(errors**2, axis=1))))


@dataclass
class Camera:
    """Pinhole camera with optional ROS plumb-bob or rational distortion."""

    K: np.ndarray
    base_from_camera: np.ndarray
    distortion: tuple = ()

    def __post_init__(self):
        self.K = np.asarray(self.K, float).reshape(3, 3)
        self.base_from_camera = np.asarray(self.base_from_camera, float).reshape(4, 4)
        self.distortion = tuple(self.distortion)
        if len(self.distortion) not in (0, 4, 5, 8):
            raise ValueError(
                "Expected rectified pixels or 4, 5 or 8 distortion coefficients"
            )

    @classmethod
    def from_ros(cls, info, base_from_camera=None):
        """Accept saved CameraInfo with tf=[x,y,z,qx,qy,qz,qw] or an explicit TF."""
        if info.get("distortion_model") not in (
            None,
            "",
            "plumb_bob",
            "rational_polynomial",
        ):
            raise ValueError("Rectify this camera model first")
        if base_from_camera is None:
            tf = info["tf"]
            base_from_camera = transform(tf[:3], tf[3:])
        return cls(info["k"], base_from_camera, info.get("d", ()))

    @property
    def origin(self):
        return self.base_from_camera[:3, 3]

    @property
    def rotation(self):
        return self.base_from_camera[:3, :3]

    def _distort(self, xy):
        if not any(self.distortion):
            return xy
        k1, k2, p1, p2, k3, k4, k5, k6 = self.distortion + (0,) * (
            8 - len(self.distortion)
        )
        x, y = xy[..., 0], xy[..., 1]
        r = x * x + y * y
        scale = (1 + r * (k1 + r * (k2 + r * k3))) / (1 + r * (k4 + r * (k5 + r * k6)))
        return np.stack(
            (
                x * scale + 2 * p1 * x * y + p2 * (r + 2 * x * x),
                y * scale + 2 * p2 * x * y + p1 * (r + 2 * y * y),
            ),
            axis=-1,
        )

    def rays(self, uv):
        """Directions in the base frame scaled to one metre of optical depth."""
        uv = np.asarray(uv, float)
        pixels = np.concatenate([uv, np.ones_like(uv[..., :1])], axis=-1)
        distorted = (pixels @ np.linalg.inv(self.K).T)[..., :2]
        xy = distorted.copy()
        if any(self.distortion):
            for _ in range(12):
                error = distorted - self._distort(xy)
                if np.all(np.abs(error) < 1e-10):
                    break
                xy += error
            if not np.all(np.abs(distorted - self._distort(xy)) < 1e-7):
                raise ValueError("Cannot undistort these pixels with this calibration")
        return np.concatenate([xy, pixels[..., 2:]], axis=-1) @ self.rotation.T

    def project(self, xyz):
        points = (np.asarray(xyz, float) - self.origin) @ self.rotation
        if np.any(points[..., 2] <= 0):
            raise ValueError("Point behind the camera")
        xy = self._distort(points[..., :2] / points[..., 2:])
        return xy @ self.K[:2, :2].T + self.K[:2, 2]
