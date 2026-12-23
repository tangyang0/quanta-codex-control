"""Collect three streams on the robot host, retaining timestamps. No actuator access."""

import argparse
import json
import shutil
import socket
import struct
import subprocess
import sys
import time
from contextlib import ExitStack
from pathlib import Path
from select import select

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from settings import ROOT, container, profile

VIEWS = ("front", "left", "right")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("name")
    parser.add_argument("--limit", type=int, default=1200)
    args = parser.parse_args()
    if not args.name.replace("-", "").replace("_", "").isalnum() or args.limit < 3:
        raise ValueError("Bad name or maximum duration")
    c = profile(name="desktop")
    if c.get("hostname") and socket.gethostname() != c["hostname"]:
        raise RuntimeError("Wrong host")
    command = [
        "docker",
        "exec",
        "-i",
        container(c, "tools"),
        "bash",
        "-lc",
        'source /opt/xr/bot/setup.bash >/dev/null && exec python3 -u -c "$@"',
        "record",
        (ROOT / "recording/subscribe.py").read_text(),
        str(args.limit),
        *[c["camera_topics"][k] for k in VIEWS],
    ]
    out = ROOT / "runs" / args.name
    out.mkdir(parents=True, mode=0o700)
    recent = {}
    ready = False
    start = time.monotonic()
    with ExitStack() as stack:
        joints = stack.enter_context((out / "joints.csv").open("x", buffering=1))
        print(
            "stamp_ns,left1,left2,left3,left4,left5,left6,right1,right2,right3,right4,right5,right6,left_grip,right_grip",
            file=joints,
        )
        (out / "geometry.json").write_text(
            json.dumps(
                {
                    side: {
                        k: c["arms"][side][k]
                        for k in ("base_xyz", "base_rpy", "tool_xyz")
                    }
                    for side in ("left", "right")
                }
            )
        )
        files = [stack.enter_context((out / (k + ".mjpg")).open("xb")) for k in VIEWS]
        log = stack.enter_context((out / "frames.csv").open("x", buffering=1))
        child = stack.enter_context(
            subprocess.Popen(command, stdout=subprocess.PIPE, bufsize=0)
        )

        def take(n):
            data = bytearray()
            while len(data) < n:
                if not select([child.stdout], [], [], 4)[0]:
                    raise TimeoutError("Camera stream timed out")
                b = child.stdout.read(n - len(data))
                if not b:
                    if not data and child.wait() == 0:
                        return b""
                    raise RuntimeError("Capture interrupted")
                data.extend(b)
            return data

        try:
            while not (out / "end").exists():
                header = take(13)
                if not header:
                    break
                i, t, n = struct.unpack("!BQI", header)
                if i == 3 and n == 112:
                    print(t, *struct.unpack("!14d", take(n)), sep=",", file=joints)
                    continue
                if i not in range(3) or n > 4 * 1024**2:
                    raise ValueError("Bad frame")
                raw = take(n)
                if len(raw) != n:
                    raise ValueError("Truncated frame")
                f = files[i]
                offset = f.tell()
                f.write(raw)
                print(i, t, offset, n, sep=",", file=log)
                recent[i] = t
                if (
                    len(recent) == 3
                    and max(recent.values()) - min(recent.values()) < 100_000_000
                ):
                    if not ready:
                        ready = True
                        print("Three streams online", args.name, flush=True)
                    (out / "active").touch()
                if time.monotonic() - start > 3 and (
                    len(recent) != 3 or time.time_ns() - min(recent.values()) > 10**9
                ):
                    raise RuntimeError("Missing or stale view")
                if shutil.disk_usage(out).free < 2_000_000_000:
                    raise RuntimeError("Low storage")
        finally:
            child.stdout.close()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.terminate()
            (out / "active").unlink(missing_ok=True)
    if not ready:
        raise RuntimeError("Not synchronized")
    (out / "complete").touch()


if __name__ == "__main__":
    main()
