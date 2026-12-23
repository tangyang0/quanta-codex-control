"""Reusable pose planning. Base-frame positions in metres, rotations tool to base."""

from dataclasses import dataclass
import numpy as np
from box import fk


@dataclass
class Pose:
    xyz: np.ndarray
    rotation: np.ndarray

    def __post_init__(self):
        self.xyz = np.asarray(self.xyz, dtype=float).reshape(3)
        self.rotation = np.asarray(self.rotation, dtype=float).reshape(3, 3)

    @classmethod
    def from_joints(cls, q, arm):
        return cls(*fk(q, arm))

    def shifted(self, delta):
        return Pose(self.xyz + delta, self.rotation)

    def to_base(self, point):
        return self.xyz + self.rotation @ point

    def to_tool(self, point):
        return self.rotation.T @ (point - self.xyz)
