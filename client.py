"""Local SSH client. Use only on a commissioned unit for an authorized live task."""

import argparse, json, re, subprocess, sys
from pathlib import Path
from planning import validate
from settings import profile, MODELS


def encode(plan, ready):
    validate(plan)
    if plan.get("reference_only") or "token" in plan:
        raise ValueError("Historical or previously transmitted plan")
    _, kind, body = ready.split(" ", 2)
    pose, token = body.rsplit(" ", 1)
    if kind != "ready" or not re.fullmatch("[0-9a-f]{24}", token):
        raise ValueError("Malformed session")
    q = json.loads(pose)
    if len(q) != 12 or not all(abs(a - b) < 0.035 for a, b in zip(q, plan["start"])):
        raise ValueError("Start pose mismatch")
    return json.dumps(dict(plan, token=token), allow_nan=False)


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("--profile", choices=MODELS, required=True)
    cli.add_argument("--live", action="store_true", required=True)
    cli.add_argument("--host")
    args = cli.parse_args()
    c = profile(name=args.profile)
    host = args.host or c["ssh_alias"]
    if not re.fullmatch("[A-Za-z0-9][A-Za-z0-9._-]*", host):
        cli.error("Expected SSH alias")
    cmd = [
        "ssh",
        "-T",
        "-o",
        "BatchMode=yes",
        "-o",
        "ServerAliveInterval=3",
        "-o",
        "ServerAliveCountMax=2",
        host,
        "cd ~/quanta-codex-control && OPENBLAS_NUM_THREADS=1 exec .venv/bin/python -u server.py --live "
        + args.profile,
    ]
    with subprocess.Popen(
        cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
    ) as p:
        for line in p.stdout:
            print(line, end="", flush=True)
            if " ready " not in line:
                continue
            filename = sys.stdin.readline().strip()
            if filename in ("", "exit"):
                print("exit", file=p.stdin, flush=True)
                break
            data = json.loads(Path(filename).read_text())
            validate(data, c)
            print(encode(data, line.strip()), file=p.stdin, flush=True)
    return p.returncode


if __name__ == "__main__":
    sys.exit(main())
