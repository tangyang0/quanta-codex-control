"""Assemble one observed segment using the same format as client.py."""

import numpy as np
from planning import validate, vector
from .transport import joint_steps


class Segment:
    """Use a fresh 12-joint ready pose for each segment between observations."""

    def __init__(self, config, start, side, name):
        self.config = config
        self.arm = config["arms"][side]
        self.start = vector(start, 12).astype(float)
        self.index = ("left", "right").index(side)
        self.name = name
        self.q = self.start.reshape(2, 6)[self.index]
        self.parts = []

    def move(self, name, poses, speed):
        steps = joint_steps(self.q, self.arm, poses, speed)
        if steps:
            self.q = np.asarray(steps[-1][1])
            self.parts.append([name, steps])

    def grip(self, name, opening):
        self.parts.append([name, float(opening)])

    def as_plan(self):
        plan = dict(
            name=self.name,
            profile=self.config["profile"],
            arm=self.index,
            start=self.start.tolist(),
            parts=self.parts,
        )
        validate(plan, self.config)
        return plan
