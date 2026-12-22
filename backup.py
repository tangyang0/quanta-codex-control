import argparse
from settings import profile, MODELS

cli = argparse.ArgumentParser()
cli.add_argument("--profile", required=True, choices=MODELS)
url = profile(name=cli.parse_args().profile)["camera_url"]
import subprocess as sp, time, threading, os
from pathlib import Path


def read(k):
    with open(k + ".mjpg", "wb") as f, open(k + ".csv", "w", buffering=1) as log:
        while not Path("end").exists():
            p = sp.Popen(
                [
                    "curl",
                    "-Ns",
                    "--speed-time",
                    "5",
                    "--speed-limit",
                    "100",
                    url + k,
                ],
                stdout=sp.PIPE,
            )
            buf = b""
            while not Path("end").exists():
                v = p.stdout.read1(65536)
                if not v:
                    break
                buf += v
                while (a := buf.find(b"\xff\xd8")) >= 0 and (
                    b := buf.find(b"\xff\xd9", a)
                ) > 0:
                    print(time.time(), f.tell(), b + 2 - a, sep=",", file=log)
                    f.write(buf[a : b + 2])
                    f.flush()
                    buf = buf[b + 2 :]
            p.terminate()
            p.wait()


for k in ["front", "left", "right"]:
    threading.Thread(target=read, args=(k,)).start()
