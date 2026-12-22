import numpy as np, sys, io, re
from PIL import Image


def frames(n):
    a = [
        np.asarray(Image.open(io.BytesIO(x)).crop((527, 369, 637, 412)), float)
        for x in re.findall(
            b"\xff\xd8.*?\xff\xd9", open(n + "front.stream", "rb").read(), re.S
        )
    ]
    return [np.max(g, axis=0) for g in np.array_split(a, 3)]


def mask(g):
    return (g[:, :, 1] > 110) & (g[:, :, 2] > 70)


if __name__ == "__main__":
    for n in sys.argv[1:]:
        m = mask(frames(n)[0])
        print("".join(str(i // 10 % 10) for i in range(110)))
        print("".join(str(i % 10) for i in range(110)))
        for i, r in enumerate(m[11:39]):
            print("".join("#" if x else "." for x in r), i + 11)


def read(g):
    m = mask(g)
    s = ""
    for x in (47, 62, 77, 92):
        b = "".join(
            str(int(m[y - 1 : y + 2, x + dx - 1 : x + dx + 2].sum() >= 3))
            for dx, y in [
                (1, 15),
                (5, 20),
                (4, 30),
                (-1, 35),
                (-6, 30),
                (-5, 20),
                (0, 25),
            ]
        )
        s += dict(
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
                ],
                "0123456789 ",
            )
        ).get(b, "?")
    return s[:2] + "." + s[2:]
