"""Read-only scale estimate. Two decimal places assumed for this specific layout."""

import json
import re
import shlex
import subprocess
from decimal import Decimal

import numpy as np

from settings import profile
from workcell import ROOT

DIGITS = dict(
    zip(
        [
            "1111110",
            "0110000",
            "1101101",
            "1111001",
            "0110011",
            "1011011",
            "1011111",
            "1110000",
            "1111111",
            "1111011",
            "0000000",
            "0000001",
        ],
        "0123456789 -",
        strict=True,
    )
)


def decode(samples):
    x = np.asarray(samples)
    if x.shape not in ((24, 6, 7), (72, 6, 7)) or not np.isfinite(x).all() or x.min() < 0 or x.max() > 9:
        raise ValueError("Invalid scale samples")
    readings = []
    for window in np.split(x, 3):
        peak = window.max(axis=0)
        if ((peak > 1) & (peak < 4)).any():
            raise ValueError("Ambiguous display segments")
        digits = "".join(
            DIGITS.get("".join(str(int(v >= 4)) for v in row), "?") for row in peak
        ).strip()
        if not re.fullmatch(r"-?\d{3,6}", digits):
            raise ValueError("Unreadable scale")
        readings.append(digits)
    values = sorted(int(v) for v in readings)
    if values[-1] - values[0] > 2:
        raise ValueError("Unstable scale")
    return Decimal(values[1]).scaleb(-2)


def main():
    c = profile(name="desktop")
    if not re.fullmatch("[A-Za-z0-9][A-Za-z0-9._-]*", c["ssh_alias"]):
        raise ValueError("Invalid SSH alias")
    dx, dy = map(int, c.get("scale_offset_px", [0, 0]))
    # Keep the original target as a fallback for older operator profiles.
    command = shlex.join([
        "docker", "exec", "-i", "--", c["containers"]["tools"] or "desktop-debug-1",
        "bash", "-lc", 'source /opt/xr/bot/setup.bash && exec python3 - "$@"',
        "scale", str(dx), str(dy),
        c.get("camera_topics", {}).get("front", "/camera_head_front/color/image_raw/compressed"),
    ])
    script = (ROOT / "robot_sdk/scale_samples.py").read_text()
    for count in (24, 72):
        result = subprocess.check_output(
            ["ssh", "-T", "-oBatchMode=yes", "-oStrictHostKeyChecking=yes",
             c["ssh_alias"], command if count == 24 else command + " 72"],
            input=script, text=True, timeout=15,
        )
        try:
            reading = decode(json.loads(result))
        except ValueError:
            if count == 72:
                raise
            continue
        print(f"{count} 帧三组中位数 {reading:.2f} g，按两位小数解释。")
        return


if __name__ == "__main__":
    main()
