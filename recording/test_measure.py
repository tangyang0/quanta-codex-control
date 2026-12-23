"""Offline tests with synthetic encoder data. No robot connection."""

import unittest

import numpy as np

from recording.measure import align


class MeasurementTest(unittest.TestCase):
    def setUp(self):
        self.arms = {
            s: {
                "base_xyz": [0, 0, 0],
                "base_rpy": [0, 0, 0],
                "tool_xyz": [0.21408, 0, -0.00593],
            }
            for s in ("left", "right")
        }
        self.samples = np.zeros((6, 15))
        self.ticks = np.arange(6) * 20_000_000
        self.samples[:, 0] = self.ticks

    def test_five_mm(self):
        # J2 and J3 rotate oppositely. Only the 260 mm segment changes its angle.
        theta = np.arcsin(5 / 260)
        self.samples[-3:, 8] = theta
        self.samples[-3:, 9] = -theta
        lag, p, _ = align(self.samples, self.ticks, self.arms)
        self.assertAlmostEqual(p[-1, 5] - p[0, 5], 5)
        np.testing.assert_allclose(p[:, :3] - p[0, :3], 0)
        self.assertEqual(lag.max(), 0)

    def test_missing_data(self):
        with self.assertRaises(ValueError):
            align(self.samples[[0, 5]], self.ticks, self.arms)
        with self.assertRaises(ValueError):
            align(self.samples, self.ticks + 500_000_000, self.arms)
