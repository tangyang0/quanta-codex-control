"""Local observations and curated cases. Never issue motion commands."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import sys
import time
from uuid import uuid4

from settings import MODELS, ROOT
from experience_context import Context, known, UNKNOWN

KEYS = ("task", "profile", "setup", "scene")


def scene_key(scene):
    """A label or a stable fingerprint of current installation and material evidence."""
    if isinstance(scene, dict):
        if not all(known(scene.get(k)) for k in ("tool", "material", "layout", "calibration")):
            return None
        try:
            encoded = json.dumps(scene, sort_keys=True, allow_nan=False).encode()
        except (ValueError, TypeError):
            return None
        return "scene-" + hashlib.sha256(encoded).hexdigest()[:24]
    return scene


def bound(case):
    return case.get("kind") != "archive" and case.get("profile") in MODELS and all(
        isinstance(case.get(k), str) and known(case[k]) for k in KEYS
    )


def save(case, *, root=ROOT, curated=False):
    case = {k: v for k, v in case.items() if k not in ("device", "device_id", "device_sn", "hostname")}
    key = case["id"]
    if not re.fullmatch(r"[\w-]+", key):
        raise ValueError("Invalid case ID")
    directory = Path(root) / "runs/experience"
    if curated:
        if case.get("kind") not in ("observation", "measurement"):
            raise ValueError("Only observations and measurements can be curated")
        if not bound(case) or not re.fullmatch(r"[\w-]+", case["task"]):
            raise ValueError("A curated case needs a profile, task, setup and scene")
        directory = Path(root) / "examples" / case["task"] / "cases"
    content = json.dumps(case, indent=2, ensure_ascii=False, allow_nan=False)
    directory.mkdir(parents=True, exist_ok=True)
    dest = directory / (key + ".json")
    with dest.open("x", encoding="utf-8") as f:
        f.write(content + "\n")
    return dest


def make_case(task, profile, setup, outcome, lesson, facts=None, *,
              device=None, scene=None, kind="observation"):
    now = datetime.now(timezone.utc)
    return dict(id=now.strftime("%Y%m%dT%H%M%S") + "-" + uuid4().hex[:12],
                recorded_at=now.isoformat(), task=task, profile=profile,
                setup=setup or UNKNOWN, scene=scene_key(scene) or UNKNOWN, kind=kind,
                outcome=outcome, lesson=lesson, facts=facts or {})


def record(task, profile, setup, outcome, lesson, facts=None, *, root=ROOT, **scope):
    return save(make_case(task, profile, setup, outcome, lesson, facts, **scope), root=root)


def recall(task=None, profile=None, setup=None, *, device=None, scene=None, root=ROOT):
    """Browsing allows partial filters. Only match() selects reusable evidence."""
    results = {}
    filters = dict(task=task, profile=profile, setup=setup, scene=scene_key(scene))
    for pattern in ("runs/experience/*.json", "examples/*/cases/*.json"):
        for path in sorted(Path(root).glob(pattern)):
            try:
                case = json.loads(path.read_text(encoding="utf-8"))
                if not isinstance(case, dict) or not isinstance(case.get("facts"), dict):
                    continue
                case.pop("device", None)
                if not all(isinstance(case.get(k), str) for k in ("id", "recorded_at", "task")):
                    continue
                if pattern.startswith("examples") and path.parent.parent.name != case["task"]:
                    continue
                if all(v is None or case.get(k) == v for k, v in filters.items()):
                    results[case["id"]] = case
            except (OSError, ValueError) as exc:
                print("WARNING experience", path.name, exc, file=sys.stderr)
    return sorted(results.values(), key=lambda c: c["recorded_at"], reverse=True)


def session_scope(session, task, *, root=ROOT):
    """Reuse only one unambiguous profile and scene within a live connection."""
    scopes = [dict((k, c.get(k)) for k in KEYS) for c in recall(task, root=root)
              if c.get("kind") == "execution" and c["facts"].get("session") == session]
    if not scopes or any(c != scopes[0] for c in scopes):
        raise ValueError("Session has missing or conflicting scene evidence")
    return {k: v or UNKNOWN for k, v in scopes[0].items() if k != "task"}


def match(task, profile, setup, *, device=None, scene=None, root=ROOT):
    """Filter before exposing measurements. A later failure invalidates older priors."""
    scope = dict(task=task, profile=profile, setup=setup, scene=scene_key(scene))
    cases = recall(task, root=root)
    exact = []
    if bound(scope):
        exact = [c for c in cases if bound(c) and all(c[k] == scope[k] for k in KEYS)]
    reason = "missing_context" if not bound(scope) else "new_context"
    if exact:
        reason = "no_measurement"
    reusable = []
    for case in exact:
        if case.get("outcome") != "completed":
            reason = "recent_failure"
            break
        if case.get("kind") in ("observation", "measurement"):
            reusable.append(case)
    methods = [c["id"] for c in cases if c.get("profile") == profile
               and c.get("kind") != "execution" and c not in exact]
    return dict(reusable=reusable, exact_count=len(exact), method_ids=methods[:3],
                reference_count=len(cases) - len(exact),
                latest=exact[0]["id"] if exact else None,
                reason="matched" if reusable else reason,
                reference_ids=[c["id"] for c in cases if c.get("kind") != "execution"][:3],
                verify=["layout", "grasp", "clearance", "tracking"],
                revalidate=not reusable)


class Execution:
    """Track controller evidence per plan, including sessions without client.py."""
    def __init__(self, config, plan, session, context=None):
        self.start = time.monotonic()
        context = context or Context(config)
        try:
            self.scope = context.resolve(plan)
            self.scope["scene"] = scene_key(self.scope["scene"]) or UNKNOWN
        except (ValueError, TypeError, KeyError, AttributeError):
            self.scope = dict(task=plan.get("task") or UNKNOWN, profile=config["profile"],
                              setup=UNKNOWN, scene=UNKNOWN)
        self.facts = dict(session=session, plan=plan.get("name"), arm=plan.get("arm"),
                          actions=[], gaps=[], home_confirmed=False)
        self.facts["unverified"] = [k for k in KEYS if not known(self.scope.get(k))]
        if self.facts["unverified"]:
            self.facts["missing_observations"] = context.missing
        self.terminal = False
        self.facts["plan_digest"] = hashlib.sha256(
            json.dumps(plan.get("parts"), separators=(",", ":")).encode()
        ).hexdigest()

    def lookup(self):
        info = match(**self.scope)
        ids = [c["id"] for c in info.pop("reusable")]
        self.facts["matched_ids"] = ids[:3]
        return dict(**self.scope, **info, missing=self.facts.get("missing_observations", []), session=self.facts["session"], reusable_ids=ids[:3])

    def event(self, name, *data):
        if name == "action":
            self.facts["actions"].append([data[0], round(time.monotonic()-self.start, 3)])
        elif name == "pose":
            self.facts.setdefault("feedback", []).append(
                dict(action=data[0], joints=data[1], gaps=data[2]))
        elif name == "grip":
            self.facts.setdefault("grip_targets", []).append(float(data[-1]))
        elif name == "gap":
            self.facts["gaps"].append(float(data[0]))
        elif name == "incomplete":
            self.facts["incomplete"] = data[-1]
        elif name in ("end", "home_confirmed"):
            self.terminal = True
            self.facts["home_confirmed"] = name == "home_confirmed"
            if self.facts["home_confirmed"]:
                self.facts["home_joints"] = data[0]

    def finish(self, error=None):
        self.facts["elapsed_s"] = round(time.monotonic()-self.start, 3)
        if error is not None:
            self.facts["error"] = type(error).__name__
            self.facts["reason"] = str(error)[:240]
        outcome = "completed" if self.terminal and error is None else (
            "partial" if self.facts["actions"] else "failed")
        return make_case(**self.scope, outcome=outcome, kind="execution",
                         lesson="控制器执行记录。物料、夹持和落点需另行验证。", facts=self.facts)


def curate(key, *, root=ROOT):
    """Copy only a reviewed local observation, never a controller receipt."""
    if not re.fullmatch(r"[\w-]+", key):
        raise ValueError("Invalid case ID")
    source = Path(root) / "runs/experience" / (key + ".json")
    case = json.loads(source.read_text(encoding="utf-8"))
    if case.get("id") != key or case.get("kind") not in ("observation", "measurement"):
        raise ValueError("Review an observation or measurement before curating")
    return save(case, root=root, curated=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="operation", required=True)
    for name in ("list", "match", "record"):
        cmd = commands.add_parser(name)
        required = name != "list"
        cmd.add_argument("task", nargs=None if required else "?")
        cmd.add_argument("--profile", choices=MODELS)
        cmd.add_argument("--session")
        cmd.add_argument("--device", help=argparse.SUPPRESS)  # ignored for older clients
        for key in ("setup", "scene"):
            cmd.add_argument("--" + key)
    cmd.add_argument("--outcome", required=True, choices=["completed", "partial", "failed"])
    cmd.add_argument("--lesson", required=True)
    cmd.add_argument("--facts", type=json.loads)
    curate_cmd = commands.add_parser("curate", help="Copy a reviewed local case to examples")
    curate_cmd.add_argument("key")
    args = vars(parser.parse_args())
    operation = args.pop("operation")
    session = args.pop("session", None)
    if session:
        if not args["task"]:
            parser.error("--session requires task")
        try:
            observed = session_scope(session, args["task"])
        except ValueError as exc:
            parser.error(str(exc))
        if any(args[k] is not None and args[k] != v for k, v in observed.items()):
            parser.error("Provided context conflicts with the session")
        args.update(observed)
    if operation == "curate":
        print(curate(args["key"]))
    elif operation == "record":
        if not args["profile"] or (args["facts"] is not None and not isinstance(args["facts"], dict)):
            parser.error("Supply a profile or session and a JSON object for facts")
        print(record(**args))
    else:
        result = (match if operation == "match" else recall)(**args)
        print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
