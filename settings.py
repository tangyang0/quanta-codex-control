import json, socket, os
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parent
MODELS = {"wheeled": 2, "desktop": 3}


def select(name):
    if name not in MODELS:
        raise ValueError("Unknown profile")
    os.environ["QUANTA_PROFILE"] = name


def identify(sdk):
    reply = sdk.call(
        "System",
        "GetModelType",
        "xr.sdk.ModelTypeResult",
        sdk.message("google.protobuf.Empty"),
    )
    return reply.model_type


def verify_model(sdk, c):
    actual = identify(sdk)
    if actual != MODELS[c["profile"]]:
        raise RuntimeError(f"SDK model {actual} differs from {c['profile']}")
    return actual


def profile(live=False, name=None):
    name = name or os.environ.get("QUANTA_PROFILE", "wheeled")
    if name not in MODELS:
        raise ValueError("Unknown profile")
    path = ROOT / f"config/{name}.local.json"
    if live and not path.is_file():
        raise RuntimeError(f"Missing {path.name}. Live control disabled.")
    data = json.loads(
        (path if path.exists() else ROOT / f"config/{name}.json").read_text()
    )
    if data.get("profile") != name:
        raise ValueError("Profile file mismatch")
    if live:
        if data["hostname"] != socket.gethostname() or any(
            data.get(k) is not True
            for k in ("motion_enabled", "geometry_verified", "scene_verified")
        ):
            raise RuntimeError(
                "Host, geometry, scene or motion authorization unconfirmed"
            )
        if not containers_ready(data):
            raise ValueError("Missing container mapping")
        for side in ("left", "right"):
            arm = data["arms"][side]
            for k, n in (
                ("base_xyz", 3),
                ("base_rpy", 3),
                ("tool_xyz", 3),
                ("lower", 6),
                ("upper", 6),
            ):
                v = np.asarray(arm[k], float)
                if v.shape != (n,) or not np.isfinite(v).all():
                    raise ValueError(f"Missing or invalid {side} {k}")
            if not np.all(np.array(arm["lower"]) < arm["upper"]):
                raise ValueError("Invalid limits")
        for k, cap in (
            ("tcp_mps", 0.30),
            ("joint_rad_s", 1.12),
            ("joint_rad_s2", 3.91),
            ("grip_max", 0.31),
        ):
            if not 0 < data["motion"][k] <= cap:
                raise ValueError("Invalid " + k)
    return data


def containers_ready(c):
    required = ["sdk", "tools"]
    if c["motion"]["mode9"]:
        required.append("client")
    return all(c["containers"][k] for k in required)
