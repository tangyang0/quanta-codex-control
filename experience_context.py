"""Read-only context at task start. No motion planning or camera coordinates for control."""
import base64
import hashlib
import io
import json
import re
import sys

import numpy as np
from PIL import Image

UNKNOWN = "unknown"


def known(value):
    if isinstance(value, str):
        return value.strip().lower() not in ("", "unknown", "未知", "unverified", "*", "default")
    if isinstance(value, (tuple, list, dict)):
        return bool(value) and all(known(v) for v in (value.values() if isinstance(value, dict) else value))
    return type(value) in (int, float) and np.isfinite(value)


def digest(value):
    data = json.dumps(value, sort_keys=True, allow_nan=False).encode()
    return hashlib.sha256(data).hexdigest()[:24]


def tray_layout(image):
    """Coarse layout only for the front-facing three white trays on a green bench."""
    rgb = np.asarray(image.convert("RGB").resize((320, 180)), dtype=int)
    green = rgb[:, :, 1] - rgb[:, :, 0] > 26
    white = (rgb.min(axis=2) > 138) & (np.ptp(rgb, axis=2) < 60)
    if green[42:60, 65:255].mean() < .6:
        return None
    rows = []
    for y in (90, 100):
        bright = white[y-3:y+4].sum(axis=0) >= 4
        edges = np.flatnonzero(np.diff(np.r_[False, bright, False])).reshape(-1, 2)
        spans = [(a, b) for a, b in edges if b-a >= 26]
        if len(spans) != 3 or not (spans[1][0] < 160 < spans[1][1]):
            return None
        rows.extend(spans)
    # Vertical changes matter even if horizontal edges are stationary.
    bounds = []
    for a, b in rows[:3]:
        x = (a+b)//2
        col = white[50:150, x-4:x+5].sum(axis=1) >= 5
        if col.sum() < 20:
            return None
        bounds.append([int(np.argmax(col))+50, 149-int(np.argmax(col[::-1]))])
    return np.rint(np.array(rows + bounds)/2).astype(int).tolist()


def front_layout(cfg):
    if cfg["profile"] != "desktop" or not cfg.get("camera_topics", {}).get("front"):
        return None
    from desktop_preflight import inspect
    front = dict(cfg, camera_topics={"front": cfg["camera_topics"]["front"]})
    raw = inspect(front, photos=True)["frames"]["front"]
    with Image.open(io.BytesIO(base64.b64decode(raw))) as image:
        return tray_layout(image)


def description(text):
    task = "weigh" if re.search(r"称重|称量|定量投料|weigh", text, re.I) else None
    materials = [name for name, pattern in (
        ("al-pellets", r"铝颗粒|铝粒|alumini?um (?:pellets|granules)"),
        ("mg-nb", r"镁铌|mg[- ]?nb"),
    ) if re.search(pattern, text, re.I)]
    return task, materials[0] if len(materials) == 1 else None


class Context:
    """One observed setup for a task. Explicit observations refresh it in-session."""
    def __init__(self, config):
        self.cfg = config
        self.task = None
        self.seen = {}
        self.missing = []
        self.description_task = None

    def resolve(self, plan):
        cfg = self.cfg
        text = str(plan.get("task_description") or "")
        inferred, material = description(text)
        if text or plan.get("new_scene") or plan.get("task"):
            self.description_task = plan.get("task") or inferred
        task = self.description_task or cfg.get("task") or plan.get("name") or UNKNOWN
        obs = plan.get("observation") or {}
        fresh = task != self.task or plan.get("new_scene") or (
            text and (material or UNKNOWN) != self.seen.get("description_material"))
        if fresh:
            self.seen = {}
            self.task = task
        fields = ("material", "tool", "containers", "layout", "calibration")
        if text:
            self.seen["description_material"] = material or UNKNOWN
            if fresh:
                self.seen["material"] = material or UNKNOWN
        self.seen.update({k: obs[k] for k in fields if k in obs})
        if fresh and task == "weigh" and "layout" not in self.seen and not plan.get("scene"):
            self.seen["layout"] = UNKNOWN
            try:
                layout = front_layout(cfg)
                if layout:
                    self.seen.update(layout=layout)
                    self.seen.setdefault("containers", "three-white-trays")
            except Exception as exc:
                print("WARNING scene capture", type(exc).__name__, file=sys.stderr)
        data = {k: self.seen.get(k, cfg.get(k)) for k in fields}
        arms = cfg.get("arms", {})
        tcp = [arms.get(a, {}).get("tool_xyz") for a in ("left", "right")]
        if not data["tool"] and known(tcp) and "tool" not in self.seen:
            data["tool"] = "tcp-" + digest(tcp)
        base = [[arms.get(a, {}).get(k) for k in ("base_xyz", "base_rpy")]
                for a in ("left", "right")]
        if not data["calibration"] and known(base) and "calibration" not in self.seen:
            data["calibration"] = "base-" + digest(base)
        self.missing = [k for k in fields if not known(data[k])]
        setup = [data[k] for k in ("material", "tool", "containers")]
        key = "setup-" + digest(setup) if known(setup) else UNKNOWN
        scene = [data["layout"], data["calibration"], tcp if known(tcp) else None]
        revision = "scene-" + digest(scene) if known(scene[:2]) else UNKNOWN
        # Observations supersede static defaults. Never silently fall back after a failed refresh.
        if not self.seen and not plan.get("new_scene"):
            key, revision = cfg.get("setup") or key, cfg.get("scene") or revision
        return dict(task=task, profile=cfg["profile"],
                    setup=plan.get("setup") or key, scene=plan.get("scene") or revision)
