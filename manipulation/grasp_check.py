"""Interpret measured gaps in the robot's own units, never as grams."""

import math


def assess_gap(closed, lifted=None, *, empty, noise, max_drift):
    """Compare closure and post-lift readings to an empty close at the same setting.

    'retained' means the opening stayed consistent with contact. Vision or a change
    in measured load is needed to establish what moved.
    """
    if noise < 0 or max_drift < 0:
        raise ValueError("Use nonnegative measured tolerances")
    if any(
        x is None or not math.isfinite(x) for x in (closed, empty, noise, max_drift)
    ):
        return "unknown"
    if closed <= empty + noise:
        return "empty"
    if lifted is None:
        return "contact"
    if not math.isfinite(lifted):
        return "unknown"
    if lifted <= empty + noise:
        return "lost_contact"
    if abs(lifted - closed) > max_drift:
        return "shifted"
    return "retained"
