"""Send joint plans to the local or SSH-connected Quanta host."""

import argparse, json, math, re, subprocess, sys
from pathlib import Path
from planning import validate, vector
from settings import profile, MODELS, ROOT


def parse_ready(ready):
    _, kind, body = ready.split(" ", 2)
    pose, token = body.rsplit(" ", 1)
    if kind != "ready" or not re.fullmatch("[0-9a-f]{24}", token):
        raise ValueError("Malformed session")
    return vector(json.loads(pose), 12).tolist(), token


def encode(plan, ready):
    # Device-specific limits and Mode 9 support come from the robot's profile.
    validate(plan)
    if plan.get("reference_only") or "token" in plan:
        raise ValueError("Historical or previously transmitted plan")
    q, token = parse_ready(ready)
    if not all(abs(a - b) < 0.035 for a, b in zip(q, plan["start"])):
        raise ValueError("Start pose mismatch")
    return json.dumps(dict(plan, token=token), allow_nan=False)


def jog(cfg, start, side, joint, degrees):
    """Two separate trajectories so the outbound target is not smoothed away."""
    if (
        side not in ("left", "right")
        or joint not in range(1, 7)
        or not math.isfinite(degrees)
        or degrees == 0
    ):
        raise ValueError("Expected left/right, joint 1..6 and nonzero degrees")
    arm = int(side == "right")
    origin = start[arm * 6 : arm * 6 + 6]
    target = origin.copy()
    target[joint - 1] += math.radians(degrees)
    v = cfg["motion"]["tcp_mps"]
    return dict(
        name="jog",
        profile=cfg["profile"],
        start=start,
        arm=arm,
        parts=[["out", [[v, target]]], ["return", [[v, origin]]]],
    )


def grip(cfg, start, side, target):
    if side not in ("left", "right"):
        raise ValueError("Expected left or right")
    return dict(
        name="grip",
        profile=cfg["profile"],
        start=start,
        arm=int(side == "right"),
        parts=[["set_gripper", target]],
    )


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("--profile", choices=MODELS, required=True)
    cli.add_argument("--live", action="store_true", required=True)
    route = cli.add_mutually_exclusive_group()
    route.add_argument("--host")
    route.add_argument(
        "--local", action="store_true", help="Run on robot host without SSH"
    )
    job = cli.add_mutually_exclusive_group()
    job.add_argument(
        "--jog-deg",
        nargs=3,
        metavar=("SIDE", "JOINT", "DEGREES"),
        help="Move one joint by signed degrees, then return",
    )
    job.add_argument(
        "--grip",
        nargs=2,
        metavar=("SIDE", "POSITION"),
        help="Set one gripper using ROS position feedback and SDK SetPosition",
    )
    job.add_argument("--plan", type=Path, help="Send one JSON file and exit")
    for action in ("first-lift", "first-grip", "trial-close", "full-open"):
        job.add_argument("--" + action, dest="trial", action="store_const", const=action)
    args = cli.parse_args()
    if args.trial and args.profile != "desktop":
        cli.error("Use --profile desktop for desktop trials")
    c = profile(name=args.profile)
    if args.local:
        cmd = [sys.executable, "-u", str(ROOT / "server.py"), "--live", args.profile]
    else:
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
    one_shot = bool(args.trial or args.plan or args.jog_deg or args.grip)
    sent = completed = False
    with subprocess.Popen(
        cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True
    ) as p:
        for line in p.stdout:
            print(line, end="", flush=True)
            fields = line.split(maxsplit=2)
            if len(fields) < 2:
                continue
            if fields[1] in ("end", "home_confirmed"):
                completed = True
            if fields[1] != "ready":
                continue
            if one_shot and sent:
                print("exit", file=p.stdin, flush=True)
                break
            if args.trial:
                from desktop_trial import trial_plan

                start, _ = parse_ready(line.strip())
                data = trial_plan(c, start, args.trial)
            elif args.grip:
                side, target = args.grip
                start, _ = parse_ready(line.strip())
                data = grip(c, start, side, float(target))
            elif args.jog_deg:
                side, joint, degrees = args.jog_deg
                start, _ = parse_ready(line.strip())
                data = jog(c, start, side, int(joint), float(degrees))
            else:
                filename = args.plan or sys.stdin.readline().strip()
                if filename in ("", "exit"):
                    print("exit", file=p.stdin, flush=True)
                    break
                data = json.loads(Path(filename).read_text())
            print(encode(data, line.strip()), file=p.stdin, flush=True)
            sent = True
    if one_shot and not completed:
        print("Plan did not complete", file=sys.stderr)
        return p.returncode or 1
    return p.returncode


if __name__ == "__main__":
    sys.exit(main())
