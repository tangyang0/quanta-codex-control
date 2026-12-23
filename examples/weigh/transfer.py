"""Original reference generator used by rehearse.py. No I/O on import."""

import sys
import numpy as np
from box import fk, rot, solve

if __package__:
    from .build import act, current, hover, parts, right, save
else:
    from build import act, current, hover, parts, right, save

d = np.deg2rad
R0 = rot("z", d(-6)) @ rot("y", d(48))


def adjust(g, x, y, z=0):
    p, r = fk(g)
    v, e = solve(g, p + [x, y, z], r)
    assert e < 0.0003, (e, g)
    return v


def add(n, p):
    print(n, len(p), [(fk(r)[0].round(3)).tolist() for _, r in (p[0], p[-1])])
    if n in ("tilt", "upright"):
        prev = np.array(current()[6:])
        smooth = []
        for v, r in p:
            dist = (
                max(
                    np.linalg.norm(fk(x)[0] - fk(y)[0])
                    for x, y in zip(
                        np.linspace(prev, r, 11)[:-1], np.linspace(prev, r, 11)[1:]
                    )
                )
                * 10
            )
            smooth.append(
                (min(v, max(0.001, dist / (0.36 if n == "tilt" else 0.19))), r)
            )
            prev = r
        p = smooth
    act(n, p)


def lip(r, i):
    f = min(1, (i + 1) / 10)
    return adjust(r, 0.005 - 0.011 * f, 0.008 - 0.047 * f, -0.016 * f)


def main():
    parts.clear()
    mode = sys.argv[1]
    dx, dy = (
        [float(x) for x in sys.argv[2:4]] if len(sys.argv) > 3 else (-0.007, -0.005)
    )
    q = np.array(current()[6:])

    def pos(x, y, z, a):
        nonlocal q
        q, e = solve(q, [x, y, z], rot("x", d(a)) @ R0)
        assert e < 0.0003, (q, e, x, y, z)
        return q

    if mode == "park":
        act("closeL", 0.005)
        add("parkL", [(0.30, np.array(hover) * 0.16)])
        save(mode)
        return
    if mode == "approach":
        act("openR", 0.30)
        add(
            "approach",
            [
                (0.30, right("above")[0]),
                (0.16, adjust(right("above")[1], dx, dy)),
                (0.07, adjust(right("above")[2], dx, dy)),
            ],
        )
    if mode == "clamp":
        add(
            "straddle",
            [
                (0.043, pos(0.673 + dx, -0.059 + dy, z, 0))
                for z in [0.902, 0.883, 0.873]
            ],
        )
        act("clamp", 0.012)
        add("testlift", [(0.026, pos(0.673 + dx, -0.059 + dy, 0.888, 0))])
    if mode == "lift":
        add(
            "lift",
            [
                (0.035, pos(0.673 + dx, -0.059 + dy, z, a))
                for z, a in [
                    (0.896, 4),
                    (0.905, 9),
                    (0.913, 14),
                    (0.924, 19),
                    (0.935, 24),
                    (0.941, 27),
                ]
            ],
        )
    if mode == "cross":
        add(
            "cross",
            [
                (
                    0.145,
                    pos(
                        0.673 + dx + (0.667 - 0.673 - dx) * f,
                        (-0.059 + dy) * (1 - f) - 0.369 * f,
                        0.941 + 0.017 * np.sin(np.pi * f),
                        27 - 5 * f,
                    ),
                )
                for f in np.linspace(1 / 14, 1, 14)
            ],
        )

    if mode == "pour":
        add(
            "tilt",
            [
                (0.054 if i < 14 else 0.029, lip(r, i))
                for i, r in enumerate(right("poured"))
            ],
        )
    if mode == "return":
        add(
            "upright",
            [(0.09, lip(r, 24 - i)) for i, r in enumerate(right("returned")[:26])],
        )
        add(
            "replace",
            [
                (
                    0.15,
                    pos(
                        0.671 + (0.674 + dx - 0.671) * f,
                        -0.367 + (0.303 + dy) * f,
                        0.931 + 0.022 * np.sin(np.pi * f),
                        22 + 4 * f,
                    ),
                )
                for f in np.linspace(1 / 14, 1, 14)
            ],
        )
        add(
            "seat",
            [
                (0.041, pos(0.674 + dx, -0.064 + dy, z, 26))
                for z in [0.918, 0.905, 0.893]
            ],
        )
    if mode == "settle":
        add("settle", [(0.014, pos(0.674 + dx, -0.064 + dy, 0.887, 26))])
    if mode == "release":
        act("release", 0.255)
        add("withdraw", [(0.065, adjust(r, dx, dy)) for r in right("empty")])
    if mode == "finish":
        act("closeR", 0.005)
        add("parkR", [(0.30, r) for r in right("done")])
        act("home", 0)
    save(mode, 1)


if __name__ == "__main__":
    main()
