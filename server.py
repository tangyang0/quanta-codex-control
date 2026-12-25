import sys
import experience
from uuid import uuid4
import select
import fcntl, json, signal, subprocess, threading, time
import re
from contextlib import ExitStack
from pathlib import Path
import grpc
import numpy as np
from motion_defaults import actuate, HZ
from robot_sdk.quanta_sdk import SDK, JointStream, warn_gripper_status
from robot_sdk.sdk_session import Session


def vendor_home_command(shell, *args):
    return [
        "docker",
        "exec",
        "-i",
        cfg["containers"]["client"],
        "bash",
        "-c",
        "source /opt/xr/bot/setup.bash && " + shell,
        "tare-mode9",
        *args,
    ]


def vendor_home(source, stopping, sdk):
    command = vendor_home_command('exec python3 -u -c "$1" "$2"', source, cfg["profile"])
    with subprocess.Popen(command, stdin=subprocess.PIPE) as child:
        deadline = time.monotonic() + 130.0
        while (
            child.poll() is None
            and not stopping.wait(0.1)
            and time.monotonic() < deadline
        ):
            pass
        if child.poll() is None:
            child.stdin.close()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        if child.returncode == 0 and not stopping.is_set():
            return
        if child.returncode != 11:
            sdk.execute(
                "RobotControl", "EmergencyStop", sdk.message("google.protobuf.Empty")
            )
        raise RuntimeError("Vendor mode 9 homing did not confirm completion")


from planning import validate, path, feedback
from settings import (
    container,
    profile,
    ROOT as root,
    select as select_robot,
    MODELS,
)

standby = sys.argv[1:] == ["--standby", "desktop"]
if (
    __name__ != "__main__"
    or len(sys.argv) != 3
    or (sys.argv[1] != "--live" and not standby)
    or sys.argv[2] not in MODELS
):
    raise SystemExit("Select --live and a robot profile")
select_robot(sys.argv[2])
cfg = profile(live=True)
container(cfg, "tools")
if cfg.get("planner") == "trajectory_planning":
    from vendor_path import require_spacing
    require_spacing(cfg)
(root / "logs").mkdir(exist_ok=True)
(Path.home() / ".dreamlabs").mkdir(exist_ok=True)
PERIOD = 1 / HZ
stopping = threading.Event()
signal.signal(signal.SIGTERM, lambda *_: stopping.set())
signal.signal(signal.SIGINT, lambda *_: stopping.set())


def watch_connection():
    poll = select.poll()
    poll.register(sys.stdin, select.POLLHUP | select.POLLERR)
    while not stopping.is_set():
        if poll.poll(100):
            stopping.set()
            return


threading.Thread(target=watch_connection, daemon=True).start()


def status(s):
    for attempt in range(2):
        try:
            r = s.call(
                "RobotStatus",
                "GetRobotStatus",
                "xr.sdk.GetRobotStatusReply",
                s.message("xr.sdk.GetRobotStatusRequest"),
                timeout=3,
            )
            return json.loads(r.json)
        except grpc.RpcError as exc:
            if attempt or exc.code() not in (
                grpc.StatusCode.DEADLINE_EXCEEDED,
                grpc.StatusCode.UNAVAILABLE,
            ):
                raise
            if stopping.wait(0.15):
                raise RuntimeError("Execution interrupted") from exc


with ExitStack() as e:
    lock = e.enter_context((Path.home() / ".dreamlabs/arms.lock").open("a+"))
    if not standby:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    sdk = SDK()
    e.callback(sdk.close)
    subs = {}
    for k in ("left_arm", "right_arm", "left_gripper", "right_gripper"):
        # Arm feedback drives motion. Read jaws for commands or optional logging.
        subs[k] = JointStream(sdk, f"/{k}/joint_states", wait_initial=k.endswith("_arm"))
        e.callback(subs[k].close)

    def state(k, *, wait=0.15):
        d = subs[k].read(wait=wait)
        return feedback(k, d, cfg)

    def safe():
        return np.r_[state("left_arm")[0], state("right_arm")[0]]

    def gaps(*, wait=0.15):
        return np.array([state(k + "_gripper", wait=wait)[0][0] for k in ("left", "right")])

    def logged_gaps():
        try:
            return gaps(wait=0).tolist()
        except (RuntimeError, ValueError, KeyError, grpc.RpcError) as exc:
            log("WARNING", "gripper telemetry:", exc)
            return None

    if standby:
        print("STANDBY", flush=True)
        while not stopping.is_set() and not select.select([sys.stdin], [], [], 1)[0]:
            pass
        if stopping.is_set() or sys.stdin.readline() != "activate\n":
            raise SystemExit(0)
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    safe()
    d = status(sdk)
    warn_gripper_status(d)
    if (
        d["safety"]["emergency_stop_active"] is not False
        or d["execution"]["control_owner"]
    ):
        raise RuntimeError("Emergency stop or existing control owner")
    sess = Session()
    e.callback(sess.close)
    sess.beat()
    sess.thread = threading.Thread(target=sess._run, daemon=True)
    sess.thread.start()

    def mode(svc, meth, typ, value):
        if (
            stopping.is_set()
            or status(sdk)["safety"]["emergency_stop_active"] is not False
        ):
            raise RuntimeError(
                "Motion control preparation interrupted or emergency stop active"
            )
        sess.check()
        sess._check(
            sdk.call(
                svc,
                meth,
                "xr.sdk.ExecutionResult",
                sdk.message(typ, mode=value),
                timeout=8,
            ),
            meth,
        )

    def active_controllers():
        cmd = [
            "docker",
            "exec",
            cfg["containers"]["tools"],
            "bash",
            "-lc",
            "source /opt/ros/jazzy/setup.bash; source /opt/xr/core/install/setup.bash; ros2 control list_controllers",
        ]
        output = subprocess.check_output(cmd, text=True, timeout=8)
        lines = re.sub(r"\x1b\[[0-9;]*m", "", output).splitlines()
        return {
            fields[0]
            for line in lines
            if (fields := line.split()) and fields[-1] == "active"
        }

    def required_controllers(grippers=()):
        keys = ("left_arm_joint", "right_arm_joint", "safety", *grippers)
        names = {cfg["controllers"].get(key) for key in keys}
        if len(names) != len(keys) or not all(names):
            raise ValueError("Invalid controller mapping")
        return names

    def prepare_joint_control():
        motion_mode = (
            "RobotControl",
            "SetManipulatorControlMode",
            "xr.sdk.ManipulatorControlModeParam",
        )
        required = required_controllers()
        mode("System", "SetWorkMode", "xr.sdk.RobotModeParam", 3)
        mode(*motion_mode, 1)
        active = active_controllers()
        missing = required - active
        if missing:
            # Homing can leave the SDK mode cached after ROS controllers go idle.
            print("Refreshing SDK joint mode after controller idle", flush=True)
            mode(*motion_mode, 0)
            mode(*motion_mode, 1)
            active = active_controllers()
            missing = required - active
        if missing:
            raise RuntimeError(
                f'Controllers still inactive after SDK mode refresh: {", ".join(sorted(missing))}'
            )
        d = status(sdk)
        if (
            d["safety"]["emergency_stop_active"] is not False
            or d["execution"]["operation_mode"] != "sdk"
        ):
            raise RuntimeError("SDK mode unavailable")
        return active

    if stopping.is_set():
        raise RuntimeError("Disconnected")
    active = prepare_joint_control()

    def command(q, *, hold=False):
        if stopping.is_set() and not hold:
            raise RuntimeError("Execution interrupted")
        sess.check()
        sdk.execute(
            side + "ArmController",
            "SetJointPositions",
            sdk.message("xr.sdk.JointPositions", positions=q[sl].tolist()),
        )

    def play(points):
        points = np.asarray(points)
        times = points[:, 0]
        positions = points[:, 1:]
        start = last = deadline = time.monotonic()
        t = 0.0
        last_goal = positions[0]
        i = 0
        rate = 1.0
        trace = []
        history = [(start, positions[0])]
        cursor = 0
        # Joint tracking thresholds in radians, selected by robot profile.
        pause_at = np.full(12, 0.034 if cfg["profile"] == "desktop" else 0.033)
        if cfg["profile"] == "desktop" and side == "Right":
            pause_at[6 + 4] = 0.051
        while t < times[-1]:
            delay = deadline - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            now = time.monotonic()
            if stopping.is_set():
                raise RuntimeError("Execution interrupted")
            if now - start > 2 * times[-1] + 6:
                # Persist the last two seconds only after playback has stopped.
                # history[0] is the initial pose, not a sent command.
                if trace:
                    window = min(len(trace), 2 * HZ)
                    data = [
                        dict(stamp=row[0], measured=row[1:7], sent=goal[sl].tolist(),
                             progress=row[7], lag=row[8], rate=row[9], lead=row[10])
                        for row, (_, goal) in zip(trace[-window:], history[-window:], strict=True)
                    ]
                    with (root / "logs/tracking.jsonl").open("a") as output:
                        print(json.dumps(dict(time=time.time(), side=side, samples=data)), file=output)
                raise RuntimeError("Tracking timed out")
            q = safe()
            # Compare feedback with the actual command history at the measured servo delay.
            while cursor + 1 < len(history) and history[cursor + 1][0] <= now - 0.090:
                cursor += 1
            errors = abs(history[cursor][1] - q)
            lag = max(errors)
            margin = float(np.min(pause_at - errors))
            lead = max(abs(last_goal - q))
            if lead > 0.125:
                raise RuntimeError("Excessive command lead")
            if lag > (0.080 if cfg.get("weigh_policy") == "weigh202" and cfg["profile"] == "desktop" else 0.066 if cfg["profile"] == "desktop" else 0.065):
                raise RuntimeError(f"Arm did not track the trajectory ({lag:.3f} rad)")
            # Ease into the existing tracking hold instead of toggling at full speed.
            target_rate = max(
                0.0, min(1.0, margin / 0.010, (0.115 - lead) / 0.022)
            )
            rate = min(rate + 0.025, rate + 0.15 * (target_rate - rate))
            if margin <= 0 or lead >= 0.115:
                rate = 0.0
            t = min(times[-1], t + rate * min(0.0075, now - last))
            last = now
            while i + 1 < len(times) - 1 and times[i + 1] < t:
                i += 1
            a = (t - times[i]) / (times[i + 1] - times[i])
            last_goal = (1 - a) * positions[i] + a * positions[i + 1]
            stamp = time.monotonic()
            command(last_goal)
            history.append((stamp, last_goal))
            trace.append((stamp, *q[sl], t, lag, rate, lead))
            deadline += PERIOD
            if deadline < stamp + 0.0025:
                deadline = stamp + PERIOD
        print(
            "\n".join("tick " + " ".join(map(str, row)) for row in trace),
            file=tracefile,
            flush=True,
        )

        return trace

    tracefile = e.enter_context((root / "logs/ticks.log").open("a"))

    from settings import identify
    try:
        model = identify(sdk)
        observed_profile = next((k for k, v in MODELS.items() if v == model), "unknown")
        if observed_profile != cfg["profile"]:
            observed_profile = "unknown"
    except (ValueError, RuntimeError, grpc.RpcError, TimeoutError, AttributeError):
        observed_profile = "unknown"
    context = experience.Context(dict(cfg, profile=observed_profile))
    current_run = None
    session_id = uuid4().hex

    def log(*args):
        if current_run is not None:
            current_run.event(*args)
        print(time.time(), *args, flush=True)

    def grip(v):
        key = side.lower() + "_gripper"
        g = state(key)[0][0]
        log("grip", side, g, v)

        def check():
            sess.check()
            if stopping.is_set():
                raise RuntimeError("stop")

        origin = max(g, 0)
        travel = v - origin

        def send(f):
            x = origin + travel * f
            sdk.execute(
                side + "GripperController",
                "SetPosition",
                sdk.message("xr.sdk.GripperPosition", position=float(x)),
            )

        actuate(send, check)
        a = state(key)[0][0]
        log("gap", a)
        if v > g and abs(a - v) > 0.04:
            raise RuntimeError("open incomplete")
        if v < 0.02 and a > 0.115:
            raise RuntimeError("close incomplete")
        return a

    checker = None
    weighing = cfg.get("weigh_policy") in ("desktop", "weigh202", "weigh203")
    vendor_session = None
    if weighing:
        import weigh203
        weigh203.check_policy(dict(cfg, profile=observed_profile))
        if cfg.get("planner") == "trajectory_planning":
            from vendor_path import PlannerSession
            vendor_session = PlannerSession(cfg)
            e.callback(vendor_session.close)
        else:
            from motion_audit import SessionAudit
            checker = SessionAudit(cfg)
            e.callback(checker.close)

    def execute(plan):
        global sl, side, j
        j = plan["arm"]
        sl = slice(6 * j, 6 * j + 6)
        side = ["Left", "Right"][j]
        # Homing uses both hands. A single-hand command does not need
        # the opposite gripper controller. Both arm controllers stay active.
        if any(name == "home" for name, _ in plan["parts"]):
            grippers = ("left_gripper", "right_gripper")
        elif any(not isinstance(steps, list) for _, steps in plan["parts"]):
            grippers = (side.lower() + "_gripper",)
        else:
            grippers = ()
        needed = required_controllers(grippers)
        if not needed <= active:
            missing = needed - active_controllers()
            if missing:
                raise RuntimeError(f"Controllers inactive: {', '.join(sorted(missing))}")
        start = safe()
        if max(abs(start - plan["start"])) >= 0.035:
            raise RuntimeError("Arm position differs from planned start")
        q = start[sl]
        arm = cfg["arms"][side.lower()]
        if weighing and plan.get("task") == "weigh":
            plan = dict(plan, parts=weigh203.motion_blocks(plan["parts"], q, arm))
            validate(plan, cfg)
        audit = []
        parts = []
        seen = set()
        vendor_paths = None
        if cfg.get("planner") == "trajectory_planning":
            from vendor_path import prepare
            groups = []
            for name, steps in plan["parts"]:
                if name == "home":
                    break
                if isinstance(steps, list):
                    groups.append(steps)
            if groups:
                vendor_paths = iter(prepare(cfg, start, side.lower(), groups, session=vendor_session))
        for name, steps in plan["parts"]:
            if name == "home":
                container(cfg, "client")
                parts.append((name, steps))
                break
            if isinstance(steps, list):
                if vendor_paths is not None:
                    parts.append((name, next(vendor_paths)))
                    continue
                p = path(q, steps, arm, cfg["motion"])
                q = p[-1]
                a = np.tile(start, (len(p), 1))
                a[:, sl] = p
                stride = 2 if checker is not None else 6
                for row in [*a[::stride], a[-1]]:
                    k = tuple(row.round(5))
                    if k not in seen:
                        audit.append(row.tolist())
                        seen.add(k)
                steps = np.c_[np.arange(len(p)) / HZ, a]
            parts.append((name, steps))
        if audit:
            from motion_audit import audit as audit_path

            if checker is None:
                audit_path(cfg, start, audit)
            else:
                checker.check(start, audit)
        final_status = status(sdk)
        if (
            stopping.is_set()
            or max(abs(start - safe())) > 0.008
            or final_status["safety"]["emergency_stop_active"] is not False
        ):
            raise RuntimeError(
                "Arm moved during path validation or emergency stop active"
            )
        if standby and final_status["safety"].get("fault_alerts"):
            log("WARNING", "SDK fault alerts", final_status["safety"]["fault_alerts"])
        log("begin", plan["name"], start.tolist())
        reports = []

        def report_speeds():
            for label, rows, targets in reports:
                log("tcp_speed", label, json.dumps(weigh203.speed_report(rows, arm, targets)))

        for index, (name, p) in enumerate(parts):
            log("action", name)
            if name == "home":
                if max(abs(safe())) >= 0.44:
                    raise RuntimeError("Retract arms before Mode 9")
                vendor_home((root / "home.py").read_text(), stopping, sdk)
                sess.check()
                actual = safe()
                if cfg["profile"] == "desktop" and (
                    actual.shape != (12,) or not np.isfinite(actual).all()
                    or max(abs(actual)) > 0.033
                ):
                    raise RuntimeError(f"双臂回零未到位: {actual.tolist()}")
                log("home_confirmed", actual.tolist())
                report_speeds()
                return True
            if isinstance(p, np.ndarray):
                measured = safe()
                if max(abs(measured - p[0, 1:])) > 0.036:
                    raise RuntimeError("start deviation")
                goal = p[-1, 1:]
                rows = play(p)
                settle_rad = 0.020 if cfg["profile"] == "desktop" else 0.018
                for _ in range(50):
                    if max(abs(safe() - goal)) < settle_rad:
                        break
                    command(goal)
                    time.sleep(PERIOD)
                actual = safe()
                if max(abs(actual - goal)) > (0.040 if cfg["profile"] == "desktop" else 0.032):
                    raise RuntimeError("endpoint")
                log("pose", name, actual.tolist(), logged_gaps())
                if weighing and plan.get("task") == "weigh":
                    reports.append((name, rows, [v for v, _ in plan["parts"][index][1]]))
            else:
                try:
                    a = grip(p)
                    if name == "clamp" and not 0.025 < a < 0.115:
                        raise RuntimeError("grip needs inspection")
                except (
                    RuntimeError,
                    ValueError,
                    KeyError,
                    grpc.RpcError,
                    TimeoutError,
                ) as exc:
                    # Do not run a dependent lift after an unconfirmed grasp.
                    sess.check()
                    if (
                        stopping.is_set()
                        or status(sdk)["safety"]["emergency_stop_active"] is not False
                    ):
                        raise
                    if "SDK refused" in str(exc):
                        log("FAILED", plan["name"], side, name, exc)
                    log("WARNING", side, name, exc)
                    log("incomplete", plan["name"], name)
                    return False
        log("end", plan["name"])
        report_speeds()

    import secrets

    while not stopping.is_set():
        token = secrets.token_hex(12)
        log("ready", safe().tolist(), token)
        # stdin closes with the SSH session. Never read stale commands from disk.
        while not stopping.is_set() and not select.select([sys.stdin], [], [], 1)[0]:
            sess.check()
        if stopping.is_set():
            break
        line = sys.stdin.readline()
        if not line or line.strip() == "exit":
            break
        if standby and line.strip() == "refresh":
            sess.check()
            continue
        plan = json.loads(line)
        if stopping.is_set():
            break
        if weighing:
            validate(plan, cfg)
            plan = weigh203.prepare(plan, cfg)
        current_run = experience.Execution(cfg, plan, session_id, context)
        failure = None
        try:
            validate(plan, cfg)
            try:
                log("experience_match", json.dumps(current_run.lookup(), allow_nan=False))
            except (ValueError, OSError, TypeError) as exc:
                log("WARNING", "experience lookup", exc)
            sess.check()
            if execute(plan):
                break
        except BaseException as exc:
            failure = exc
            raise
        finally:
            try:
                case = current_run.finish(failure)
                experience.save(case)
                log("experience_result", json.dumps(case, allow_nan=False))
            except (ValueError, OSError, TypeError) as exc:
                print("WARNING experience save", exc, file=sys.stderr)
            current_run = None
