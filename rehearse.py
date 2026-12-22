"""Regenerate the previous demo in temporary storage without SDK, ROS or SSH."""

import json, os, subprocess, sys, tempfile
from pathlib import Path
from settings import ROOT
from planning import path, validate, vector

example = ROOT / "examples/weigh"


def rehearse():
    arms = json.loads((ROOT / "config/example.json").read_text())["arms"]
    starts = json.loads((example / "starts.json").read_text())
    with tempfile.TemporaryDirectory() as tmp:
        for name, start in starts.items():
            (Path(tmp) / "run.log").write_text("ready " + json.dumps(start))
            batches = {"batch1": ["16", "0"], "batch2": ["2", "16"]}
            program = "build.py" if name in batches else "transfer.py"
            subprocess.run(
                [sys.executable, str(example / program), name, *batches.get(name, [])],
                env={**os.environ, "PYTHONPATH": str(ROOT)},
                cwd=tmp,
                check=True,
                stdout=subprocess.DEVNULL,
            )
            plan = json.loads((Path(tmp) / (name + ".json")).read_text())
            validate(plan)
            if plan["reference_only"] is not True:
                raise ValueError("Missing reference marker")
            j = plan["arm"]
            q = vector(start, 12)[6 * j : 6 * j + 6]
            count = 0
            for label, steps in plan["parts"]:
                if isinstance(steps, list):
                    p = path(q, steps, arms[("left", "right")[j]])
                    count += len(p)
                    q = p[-1]
            print(name, count, "planned samples")
            yield name


if __name__ == "__main__":
    print(len(list(rehearse())), "offline plans verified")
