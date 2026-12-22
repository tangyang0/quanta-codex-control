from box import *
import json, sys, re
from pathlib import Path

refs = json.loads(Path(__file__).with_name("reference.json").read_text())


def old(n):
    return refs[n]


def right(n):
    return np.array(old("transfer/" + n))[:, 6:]


def current():
    return json.loads(
        re.findall(r"(?:ready|interrupted|pose \S+) (\[.*?\])", open("run.log").read())[
            -1
        ]
    )


parts = []


def save(n, j=0):
    json.dump(
        dict(reference_only=True, name=n, start=current(), arm=j, parts=parts),
        open(n + ".json", "w"),
        default=lambda a: a.tolist(),
    )


def act(n, p):
    parts.append([n, p])


hover = old("hover")[0]


def picks(n, count, offset):
    if max(abs(np.array(current()[:6]))) < 0.055:
        act("hover", [(0.30, hover)])
        act("open", 0.28)
    else:
        assert max(abs(np.array(current()[:6]) - hover)) < 0.035
    for i in range(offset, count + offset):
        p = old("b2")[i % 6 * 20 : i % 6 * 20 + 20]
        act(
            "pick" + str(i + 1),
            list(zip([0.30, 0.30, 0.23, 0.18, 0.13, 0.09, 0.053], p[:7])),
        )
        act("pinch", 0.005)
        act(
            "carry" + str(i + 1),
            list(
                zip(
                    [0.10, 0.17, 0.23, 0.30, 0.30, 0.30, 0.30, 0.30, 0.30, 0.20],
                    p[7:17],
                )
            ),
        )
        act("drop", 0.28)
        act("clear" + str(i + 1), [(0.30, q) for q in p[17:]])
    save(n)


if __name__ == "__main__":
    picks(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]))
