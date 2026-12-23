"""Submit arm samples to the robot's standard MoveIt service."""
import json
import subprocess
from settings import ROOT, container


def audit(c, start, positions):
    if not len(positions):
        raise ValueError("Empty collision audit")
    data = {
        "left_start": list(start[:6]),
        "right_start": list(start[6:]),
        "positions": positions,
        "arms": c["arms"],
    }
    cmd = [
        "docker",
        "exec",
        "-i",
        container(c, "tools"),
        "bash",
        "-lc",
        'source /opt/ros/jazzy/setup.bash; source /opt/xr/core/install/setup.bash; exec python3 -c "$1"',
        "check",
        (ROOT / "check_path.py").read_text(),
    ]
    subprocess.run(
        cmd, input=json.dumps(data, allow_nan=False), text=True, check=True, timeout=50
    )
