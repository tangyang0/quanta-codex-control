"""Generate candidate grasp poses from observed geometry."""

import numpy as np
from . import Pose


def rim_grasp(
    edge_start, edge_end, rotation, *, fraction=0.5, contact_in_tool=(0, 0, 0)
):
    """Place the finger contact point on the observed rim, allowing for TCP offset."""
    if not 0 <= fraction <= 1:
        raise ValueError("Grasp fraction must be on the measured edge")
    contact = (1 - fraction) * np.asarray(edge_start) + fraction * np.asarray(edge_end)
    return Pose(contact - np.asarray(rotation) @ contact_in_tool, rotation)


def pick_sites(center, axis, offsets_m):
    """Offset a TCP pose along the local line of material observed in the base frame."""
    axis = np.asarray(axis, float)
    length = np.linalg.norm(axis)
    if not length:
        raise ValueError("Pick axis must have a direction")
    return [center.shifted(axis * (offset / length)) for offset in offsets_m]


def vertical_pick(contact, *, approach_m, test_lift_m):
    """Return three poses. Close at contact, then assess the grasp after a short lift."""
    return (
        contact.shifted([0, 0, approach_m]),
        contact,
        contact.shifted([0, 0, test_lift_m]),
    )
