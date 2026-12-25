"""Desktop planner bridge. No SDK calls."""
import json
import subprocess
import select
import numpy as np
from settings import ROOT
from planning import path
from motion_defaults import HZ


def query(c, start, targets):
    names = sum((c["arms"][s]["joint_names"] for s in ("left", "right")), [])
    payload = dict(names=names, start=list(start), targets=targets)
    cmd = ["docker", "exec", "-i", c["containers"]["planner"], "bash", "-lc",
           'source /opt/xr/bot/setup.bash && exec python3 -c "$1"',
           "plan", (ROOT / "desktop_planner.py").read_text()]
    p = subprocess.run(cmd, input=json.dumps(payload, allow_nan=False),
                       text=True, stdout=subprocess.PIPE, check=True, timeout=50)
    plans = json.loads(p.stdout)
    if not plans or len(plans) != len(targets):
        raise RuntimeError("Incomplete planner response")
    return plans


def require_spacing(c):
    # Read the installed description without modifying the vendor package.
    import xml.etree.ElementTree as ET
    cmd = ["docker", "exec", c["containers"]["planner"], "bash", "-lc",
           'source /opt/xr/bot/setup.bash && export AMENT_PREFIX_PATH=/tmp/quanta580-active:$AMENT_PREFIX_PATH && xacro "$(ros2 pkg prefix --share desktop_moveit_config)/config/desktop_robot.urdf.xacro"']
    robot = ET.fromstring(subprocess.check_output(cmd, timeout=10))
    def origin(side):
        elem = robot.find(f"joint[@name='{side}_arm_connector']/origin")
        return np.array([float(x) for x in elem.attrib["xyz"].split()])
    spacing = np.linalg.norm(origin("left") - origin("right"))
    expected = json.loads((ROOT / "config/assemblies.json").read_text())["desktop"]["spacing_m"]
    if not np.isclose(spacing, expected, atol=1e-6, rtol=0):
        raise RuntimeError(f"Vendor arm spacing {spacing} m differs from assembly {expected} m")


class PlannerSession:
    """Reuse the ROS client only. Re-read state and verify every trajectory."""
    def __init__(self, cfg):
        self.cfg = cfg
        self.child = None

    def query(self, start, targets):
        if self.child is None:
            self.child = subprocess.Popen([
                "docker", "exec", "-i", self.cfg["containers"]["planner"], "bash", "-lc",
                'source /opt/xr/bot/setup.bash && exec python3 -u -c "$1" --stream',
                "plan", (ROOT / "desktop_planner.py").read_text(),
            ], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        names = sum((self.cfg["arms"][s]["joint_names"] for s in ("left", "right")), [])
        request = dict(names=names, start=list(start), targets=targets)
        print(json.dumps(request, allow_nan=False), file=self.child.stdin, flush=True)
        if not select.select([self.child.stdout], [], [], 50)[0]:
            self.close()
            raise TimeoutError("Vendor planning timed out")
        line = self.child.stdout.readline()
        plans = json.loads(line) if line else None
        if not isinstance(plans, list) or not plans or len(plans) != len(targets):
            raise RuntimeError("Incomplete planner response")
        return plans

    def close(self):
        child, self.child = self.child, None
        if child is None:
            return
        child.stdin.close()
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()
        child.stdout.close()


def audit_knots(samples):
    """Combine only collinear, ordered samples. Keep every rounded corner."""
    first = 0
    for end in range(2, len(samples) + 1):
        if end < len(samples):
            delta = samples[end] - samples[first]
            axis = np.argmax(abs(delta))
            if abs(delta[axis]) > 1e-12:
                offsets = samples[first:end + 1] - samples[first]
                u = offsets[:, axis] / delta[axis]
                if np.all(np.diff(u) >= 0) and np.max(abs(offsets - u[:, None]*delta)) < 1e-10:
                    continue
        if np.max(abs(samples[end-1] - samples[first])) >= 1e-8:
            yield samples[end-1]
            first = end-1
        elif np.max(abs(samples[end-1] - samples[first])) > 1e-12:
            raise RuntimeError("Motion too small for vendor collision check")


def prepare(c, start, side, groups, session=None):
    if c["profile"] != "desktop":
        raise ValueError("Desktop only")
    require_spacing(c)
    sl = slice(0,6) if side == "left" else slice(6,12)
    arm = c["arms"][side]
    q = np.array(start, dtype=float)
    blocks, targets = [], []
    for steps in groups:
        clean = []
        prev = q[sl].copy()
        for speed, target in steps:
            target = np.asarray(target, dtype=float)
            if (target.shape != (6,) or not np.isfinite(target).all()
                    or np.any(target < arm["lower"]) or np.any(target > arm["upper"])):
                raise ValueError("Joint limits")
            if np.max(abs(target - prev)) >= 1e-6:
                clean.append((speed, target))
                prev = target
        if not clean:
            raise ValueError("Empty motion block")
        # One wheeled timing pass per action. Never blend across a block boundary.
        y = path(q[sl].copy(), clean, arm, c["motion"])
        if not np.isfinite(y).all() or not np.allclose(y[[0,-1]], [q[sl], prev], atol=1e-9, rtol=0):
            raise RuntimeError("Invalid motion endpoints")
        y[0], y[-1] = q[sl], prev
        a = np.tile(start, (len(y), 1)).astype(float)
        a[:, sl] = y
        blocks.append(np.c_[np.arange(len(y))/HZ, a])
        for knot in audit_knots(y):
            q[sl] = knot
            targets.append(q.tolist())
    plans = session.query(start, targets) if session else query(c, start, targets)
    prev = np.asarray(start)[sl]
    for target, result in zip(targets, plans, strict=True):
        indices = [result["names"].index(k)+1 for k in arm["joint_names"]]
        points = np.array(result["points"])[:, indices]
        if not np.isfinite(points).all() or np.max(abs(prev - points[0])) > 1e-7:
            raise RuntimeError("Discontinuous segment")
        prev = np.asarray(target)[sl]
        if np.max(abs(points[-1] - prev)) > 1e-7:
            raise RuntimeError("Incorrect segment endpoint")
    return blocks
