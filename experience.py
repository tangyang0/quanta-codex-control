"""Offline task notes. New observations stay local. Curated examples ship with Git."""

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
from uuid import uuid4

from settings import MODELS, ROOT


def record(task, profile, setup, outcome, lesson, facts=None, *, root=ROOT):
    """Keep one outcome per file so separate sessions cannot overwrite one another."""
    now = datetime.now(timezone.utc)
    key = now.strftime("%Y%m%dT%H%M%S") + "-" + uuid4().hex[:12]
    case = dict(
        id=key,
        recorded_at=now.isoformat(),
        task=task,
        profile=profile,
        setup=setup,
        outcome=outcome,
        lesson=lesson,
        facts=facts or {},
    )
    content = json.dumps(case, indent=2, ensure_ascii=False, allow_nan=False)
    directory = Path(root) / "runs/experience"
    directory.mkdir(parents=True, exist_ok=True)
    dest = directory / (key + ".json")
    with dest.open("x", encoding="utf-8") as f:
        f.write(content + "\n")
    return dest


def recall(task=None, profile=None, setup=None, *, root=ROOT):
    """Return matching notes. A local case copied to the curated library counts once."""
    results = {}
    filters = {"task": task, "profile": profile, "setup": setup}
    for pattern in ("runs/experience/*.json", "examples/*/cases/*.json"):
        for path in sorted(Path(root).glob(pattern)):
            case = json.loads(path.read_text(encoding="utf-8"))
            if all(
                value is None or case[key] == value for key, value in filters.items()
            ):
                results[case["id"]] = case
    return sorted(results.values(), key=lambda c: c["recorded_at"], reverse=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="operation", required=True)
    view = commands.add_parser("list", help="Show local and curated notes")
    view.add_argument("task", nargs="?")
    add = commands.add_parser("record", help="Write an ignored local note")
    add.add_argument("task")
    for cmd in (view, add):
        cmd.add_argument("--profile", choices=MODELS, required=cmd is add)
        cmd.add_argument(
            "--setup", required=cmd is add, help="Setup and material alias"
        )
    add.add_argument(
        "--outcome", required=True, choices=["completed", "partial", "failed"]
    )
    add.add_argument("--lesson", required=True)
    add.add_argument("--facts", type=json.loads, help="JSON object of measured results")
    args = vars(parser.parse_args())
    if args.pop("operation") == "list":
        print(json.dumps(recall(**args), ensure_ascii=False, indent=2))
    else:
        if args["facts"] is not None and not isinstance(args["facts"], dict):
            parser.error("--facts expects a JSON object")
        print(record(**args))


if __name__ == "__main__":
    main()
