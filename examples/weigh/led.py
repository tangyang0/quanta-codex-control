"""Four digits and a sign on the original seven-segment scale display."""

import sys, io, re
from collections import deque
from pathlib import Path
import numpy as np
from PIL import Image

DISPLAY_ROI = (527, 369, 637, 412)


def display_groups(images, roi=DISPLAY_ROI):
    """Merge multiplexed segments within three time windows, never across windows."""
    crops = [np.asarray(im.crop(roi).resize((110, 43)).convert("RGB")) for im in images]
    if len(crops) < 3:
        return []
    return [np.max(g, axis=0) for g in np.array_split(crops, 3)]


def latest(path, roi=DISPLAY_ROI):
    """Read the most recent complete JPEGs from a stream, also during capture."""
    with Path(path).open("rb") as f:
        # Pick up the tail of a long recording without decoding the whole file.
        f.seek(max(0, f.seek(0, 2) - 8 * 1024 * 1024))
        raw = f.read()
    frames = deque(
        (m.group() for m in re.finditer(b"\xff\xd8.*?\xff\xd9", raw, re.S)), maxlen=19
    )
    return display_groups((Image.open(io.BytesIO(frame)) for frame in frames), roi)


def frames(n):
    return latest(n + "front.stream")


def mask(g):
    return (g[:, :, 1] > 110) & (g[:, :, 2] > 70)


if __name__ == "__main__":
    for n in sys.argv[1:]:
        m = mask(frames(n)[0])
        print("".join(str(i // 10 % 10) for i in range(110)))
        print("".join(str(i % 10) for i in range(110)))
        for i, r in enumerate(m[11:39]):
            print("".join("#" if x else "." for x in r), i + 11)


# Top, upper-right, lower-right, bottom, lower-left, upper-left, middle.
SEGMENTS = ((1, 15), (5, 20), (4, 30), (-1, 35), (-6, 30), (-5, 20), (0, 25))
GLYPHS = dict(
    zip(
        (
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
        ),
        "0123456789 -",
    )
)


def read(g):
    m = mask(g)
    digits = ""
    for x in (47, 62, 77, 92):
        bits = "".join(
            str(int(m[y - 1 : y + 2, x + dx - 1 : x + dx + 2].sum() >= 3))
            for dx, y in SEGMENTS
        )
        digits += GLYPHS.get(bits, "?")
    # For -0.09 the sign occupies the tens digit. For -43.12 it is further left.
    sign = "-" if m[24:27, 31:37].sum() >= 10 else ""
    s = sign + digits[:2].lstrip() + "." + digits[2:]
    return s if re.fullmatch(r"-?[0-9?]{1,2}[.][0-9?]{2}", s) else "?"
