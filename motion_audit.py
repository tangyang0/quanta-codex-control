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
        "service": c.get("validity_service", "/check_state_validity"),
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


class SessionAudit:
    """One read-only ROS node per SDK session. Never reuse a validity result."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.child = subprocess.Popen([
            "docker", "exec", "-i", container(cfg, "tools"), "bash", "-lc",
            'source /opt/ros/jazzy/setup.bash; source /opt/xr/core/install/setup.bash; exec python3 -u -c "$1" --stream',
            "check", (ROOT / "check_path.py").read_text(),
        ], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)

    def check(self, start, positions):
        import select
        if not positions:
            raise ValueError("Empty collision audit")
        data = dict(left_start=list(start[:6]), right_start=list(start[6:]),
                    positions=positions, arms=self.cfg["arms"],
                    service=self.cfg.get("validity_service", "/check_state_validity"))
        print(json.dumps(data, allow_nan=False), file=self.child.stdin, flush=True)
        if not select.select([self.child.stdout], [], [], 50)[0]:
            raise TimeoutError("Collision audit timed out")
        line = self.child.stdout.readline()
        if not line:
            raise RuntimeError("Collision checker exited without approval")
        reply = json.loads(line)
        if reply != {"checked": len(positions)}:
            raise RuntimeError(f"Collision check failed: {reply}")

    def close(self):
        self.child.stdin.close()
        try:
            self.child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.child.kill()
            self.child.wait()
        self.child.stdout.close()
