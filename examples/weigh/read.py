"""Inspect saved scale image groups using the original stream prefix."""

import sys
import numpy as np
from PIL import Image

if __package__:
    from .led import frames, read
else:
    from led import frames, read


if __name__ == "__main__":
    for n in sys.argv[1:]:
        a = frames(n)
        print(n, [read(g) for g in a])
        if not a:
            continue
        Image.fromarray(np.vstack(a).astype("uint8")).resize((550, 645)).save(
            n + "scale.jpg"
        )
