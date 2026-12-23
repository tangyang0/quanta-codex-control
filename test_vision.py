import base64
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from vision.calibration import Camera, transform, fit_extrinsics
from vision.localization import on_plane, triangulate, ros_depth, depth_points


class Geometry(unittest.TestCase):
    def setUp(self):
        self.k = [[700, 0, 320], [0, 710, 240], [0, 0, 1]]
        self.quat = Rotation.from_euler("xyz", [180, 5, 7], degrees=True).as_quat()
        self.a = Camera.from_ros(
            dict(
                k=self.k,
                d=[-0.02, 0.004, 0.0001, -0.0002, 0, 0, 0, 0],
                tf=[0.2, 0.1, 1.2, *self.quat],
            )
        )
        self.b = Camera(self.k, transform([0.36, 0.1, 1.25], self.quat))

    def test_calibration_from_3d_reference_points(self):
        a = np.array([[0.0, 0.0, 0.5], [0.1, 0, 0.5], [0.1, 0.1, 0.5], [0, 0.1, 0.5]])
        b = a @ self.a.rotation.T + self.a.origin
        result, rms = fit_extrinsics(a, b)
        np.testing.assert_allclose(result, self.a.base_from_camera, atol=1e-10)
        self.assertLess(rms, 1e-10)
        with self.assertRaises(ValueError):
            fit_extrinsics([[0, 0, z] for z in range(4)], b)

    def test_distorted_multiview_and_plane(self):
        target = np.array([0.27, 0.07, 0.69])
        pixels = [(cam, cam.project(target)) for cam in (self.a, self.b)]
        xyz, errors = triangulate(pixels)
        np.testing.assert_allclose(xyz, target, atol=1e-8)
        self.assertLess(max(errors), 1e-6)
        np.testing.assert_allclose(
            on_plane(self.a, pixels[0][1], target[2]), target, atol=1e-8
        )
        moved, residuals = triangulate([pixels[0], (self.b, pixels[1][1] + [0.0, 4.0])])
        self.assertGreater(max(residuals), 1)
        self.assertGreater(np.linalg.norm(moved - xyz), 1e-4)

    def test_ambiguous_rays(self):
        with self.assertRaises(ValueError):
            triangulate([(self.a, [320, 240]), (self.b, [320, 240])])
        with self.assertRaises(ValueError):
            on_plane(self.a, [320, 240], 1.5)
        with self.assertRaises(ValueError):
            self.a.project([0.2, 0.1, 1.3])

    def test_unregistered_depth_padded_rows_and_units(self):
        raw = np.array([[0, 1000, 321], [2000, 1500, 321]], dtype=">u2")
        depth = ros_depth(
            dict(
                height=2,
                width=2,
                encoding="16UC1",
                step=6,
                is_bigendian=True,
                data=base64.b64encode(raw).decode(),
            )
        )
        np.testing.assert_allclose(depth, [[0, 1], [2, 1.5]])
        d = Camera(np.diag([2.0, 2.0, 1.0]), np.eye(4))
        c = Camera(np.diag([10.0, 10.0, 1.0]), transform([0.1, 0, 0], [0, 0, 0, 1]))
        points = depth_points(depth, d, c, (3.9, -0.2, 4.1, 0.2))
        np.testing.assert_allclose(points, [[0.5, 0, 1.0]])
        zeros = ros_depth(
            dict(
                height=1,
                width=2,
                encoding="32FC1",
                data=np.asarray([[0, np.nan]], dtype="<f4").tobytes(),
            )
        )
        self.assertEqual(depth_points(zeros, d, c, (0, 0, 2, 1)).shape, (0, 3))
