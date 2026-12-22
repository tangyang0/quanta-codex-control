import json
import socket
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def profile(live=False):
    path = ROOT / "config/local.json"
    if live and not path.is_file():
        raise RuntimeError("Missing config/local.json. Live control disabled.")
    data = json.loads(
        (path if path.exists() else ROOT / "config/example.json").read_text()
    )
    if live and (
        data["hostname"] != socket.gethostname()
        or any(
            data.get(k) is not True
            for k in ("motion_enabled", "geometry_verified", "scene_verified")
        )
    ):
        raise RuntimeError("Host, geometry, scene or motion authorization unconfirmed")
    return data
