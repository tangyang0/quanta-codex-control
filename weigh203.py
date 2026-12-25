"""Desktop weighing targets. The input contains current-scene waypoints, never recorded poses."""
import json
import re
import numpy as np
from box import fk
from planning import tcp_distance
from settings import ROOT

TARGETS = json.loads((ROOT / "config/weigh203.json").read_text())["targets_mps"]
POLICIES = ("desktop", "weigh202", "weigh203")
TURN = {"tilt_start", "tilt", "finish_pour"}


def speeds(label, count, arm):
    if not count:
        raise ValueError("Empty movement")
    key = re.sub(r"^(pick|carry|clear)\d+$", r"\1", label)
    if key == "carry":
        key = "dose_carry" if arm == 0 else "cross"
    if key == "tilt":
        # Original full arc switches after 14 of 26 waypoints.
        # For a partial arc use finish_pour explicitly near discharge.
        split = round(count * 14 / 26) if count > 1 else 0
        return [TARGETS["tilt"]] * split + [TARGETS["finish_pour"]] * (count-split)
    value = TARGETS[key]
    if isinstance(value, list):
        if count == 1:
            return [min(value)]
        return np.interp(np.linspace(0, len(value)-1, count),
                         np.arange(len(value)), value).tolist()
    return [value] * count


# Previous 203 runs submitted one plan per observation, without a task tag.
# Recognize only those motion labels, leaving jog and other tasks untouched.
RUN_PHASE = {
    "medium": "pick", "fine": "pick", "alignSmall": "pick", "smallArea": "pick",
    "dose1": "dose_carry", "dose2": "dose_carry", "testlift": "testlift",
    "rim": "approach", "center": "straddle", "deep": "straddle",
    "clamp": "straddle", "square": "straddle", "steady": "testlift",
    "testbox": "testlift", "liftbox": "lift", "clearance": "lift",
    "checkcarry": "cross", "carry": "cross", "tilt25": "tilt_start",
    "tilt55": "finish_pour", "tilt75": "finish_pour", "finish84": "finish_pour",
    "reverse": "upright", "tilt40": "upright", "tilt0": "upright",
    "returnBox": "return_box", "lowerBox": "seat", "seatBox": "settle",
    "setdown": "settle", "settleGrip": "seat", "retract": "withdraw",
    "parkLeft": "parkL",
    **{f"{kind}{i}": "pick" for kind in ("medium", "fine", "small") for i in range(1,5)},
}


def check_policy(cfg):
    if cfg["profile"] != "desktop":
        raise ValueError("Desktop weighing requires a desktop profile")
    if cfg["weigh_policy"] == "weigh202" and cfg.get("planner") != "trajectory_planning":
        raise ValueError("Legacy weigh202 requires the vendor planner")


# The 202 session used one request per batch or observation.
BATCHES = {"five", "three", "four", "near", "single", "single2", "fine"}
RIGHT_RUNS = {"align", "clamp", "lift", "carry_right", "pour", "finish_pour", "adjust"}
ALIASES = {"hover": "free", "carry_right": "cross", "pour": "tilt_start",
           "tilt_adjust": "finish_pour"}


def prepare(plan, cfg):
    policy = cfg.get("weigh_policy")
    if policy not in POLICIES:
        return plan
    task = plan.get("task", cfg.get("task"))
    run = plan.get("name")
    desktop202 = policy == "weigh202"
    known = (BATCHES | {"park"} if plan["arm"] == 0 else RIGHT_RUNS) if desktop202 else RUN_PHASE
    legacy = policy != "desktop" and task is None and run in known
    if task != "weigh" and not legacy:
        return plan
    check_policy(cfg)
    parts = []
    for name, steps in plan["parts"]:
        if isinstance(steps, list):
            # The historical workflow calls both directions "cross".
            if name == "cross" and plan["name"] == "return_box":
                name = "return_box"
            try:
                phase = name
                if plan["arm"] == 1:
                    alias = RUN_PHASE.get(name, ALIASES.get(name))
                    if alias in TURN or alias == "upright":
                        phase = alias
                if desktop202:
                    phase = ALIASES.get(phase, phase)
                    if name == "park":
                        phase = "parkL" if plan["arm"] == 0 else "parkR"
                    if run == "align" and name == "align" and plan["arm"] == 1:
                        phase = "straddle"
                elif legacy:
                    phase = RUN_PHASE.get(name, phase)
                if legacy and not desktop202 and name in ("dose1", "dose2") and any(k == "open" for k, _ in parts):
                    phase = "clear"
                if legacy and not desktop202 and name == "retract" and parts:
                    phase = "parkR"
                if phase in TURN or phase == "upright":
                    name = phase
                targets = speeds(phase, len(steps), plan["arm"])
            except KeyError:
                raise ValueError(f"Unknown weighing stage {name}, specify a calibrated phase") from None
            steps = [[v, point] for v, (_, point) in zip(targets, steps, strict=True)]
        parts.append([name, steps])
    return dict(plan, task="weigh", parts=parts)


def motion_blocks(parts, start, arm):
    """Time one observed request from fresh feedback before either collision backend."""
    frame = dict(arm, base_xyz=[0]*3, base_rpy=[0]*3)
    previous = start
    timed = []
    for name, steps in parts:
        if isinstance(steps, list):
            if name in TURN or name == "upright":
                interval = 0.19 if name == "upright" else 0.36
                arc = []
                for cap, target in steps:
                    distance = tcp_distance(previous, target, frame)
                    arc.append([min(cap, max(0.001, float(distance) / interval)), target])
                    previous = target
                steps = arc
            previous = steps[-1][1]
        timed.append([name, steps])
    return continuous(timed)


def continuous(parts):
    """Join only pre-authorized transit boundaries. Keep every contact and grip stop."""
    blocks = []
    previous = None
    for label, steps in parts:
        phase = re.sub(r"^pick[0-9]+$", "pick", label)
        if phase in TURN:
            phase = "tilt"
        if isinstance(steps, list) and (previous, phase) in {
            ("free", "free"), ("free", "align"), ("align", "pick"),
            ("tilt", "tilt"), ("cross", "cross"),
            ("upright", "upright"), ("return_box", "return_box"),
        }:
            old, points = blocks.pop()
            blocks.append([old+"+"+label, points+steps])
        else:
            blocks.append([label, steps])
        previous = phase if isinstance(steps, list) else None
    return blocks


def sequence(start, arm, name, phases):
    """One request per observation. IK waypoints in one phase are blended by path()."""
    parts = []
    for phase, value in phases:
        if isinstance(value, (int, float)):
            parts.append([phase, value])
        else:
            poses = list(value)
            rates = speeds(phase, len(poses), arm)
            parts.append([phase, [[v, list(q)] for v, q in zip(rates, poses, strict=True)]])
    return dict(profile="desktop", task="weigh", name=name, arm=arm,
                start=list(start), parts=parts)


def speed_report(rows, arm, targets):
    # Measure the fastest sustained 100 ms interval instead of single encoder jumps.
    data = np.asarray(rows)
    if len(data) < 2:
        return None
    times = data[:, 0]
    indices = np.searchsorted(times, times + .1)
    valid = indices < len(times)
    if not valid.any():
        return None
    ends = indices[valid]
    # Distances are invariant under the fixed base transform.
    arm = dict(arm, base_xyz=[0]*3, base_rpy=[0]*3)
    points = np.asarray([fk(q, arm)[0] for q in data[:, 1:7]])
    speed = np.linalg.norm(points[ends]-points[valid], axis=1)/(times[ends]-times[valid])
    tracking = {}
    if data.shape[1] >= 11:
        tracking = dict(hold_s=round(float(np.diff(times)[data[1:, 9] == 0].sum()), 3),
                        peak_lag_rad=round(float(data[:, 8].max()), 5))
    return dict(
        **tracking, targets_mps=targets,
        below_90pct=bool(speed.max() < .9*max(targets)),
        peak_100ms_mps=round(float(speed.max()), 4),
        elapsed_s=round(float(times[-1]-times[0]), 3),
    )
