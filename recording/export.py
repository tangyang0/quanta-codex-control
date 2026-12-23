"""Align by source timestamp. Retain the original data and per-frame mapping."""

import csv
import subprocess
import sys
from pathlib import Path

import numpy as np


def main(root):
    if not (root / "complete").exists():
        raise RuntimeError("Not a completed recording")
    sources = np.loadtxt(root / "frames.csv", delimiter=",", dtype=np.int64, ndmin=2)
    tables = [sources[sources[:, 0] == i, 1:] for i in range(3)]
    start = max(t[0, 0] for t in tables)
    end = min(t[-1, 0] for t in tables)
    if end - start < 1e9:
        raise RuntimeError("Insufficient overlap")
    ticks = (
        start
        + np.arange(int((end - start) * 30 // 10**9), dtype=np.int64) * 10**9 // 30
    )
    stamps = []
    for table, name in zip(tables, ("front", "left", "right"), strict=True):
        times = table[:, 0]
        if np.any(np.diff(times) <= 0) or np.diff(times).max() > 200_000_000:
            raise ValueError("Gap or nonmonotone timestamps")
        hi = np.clip(np.searchsorted(times, ticks), 1, len(times) - 1)
        idx = np.where(times[hi] - ticks < ticks - times[hi - 1], hi, hi - 1)
        stamps.append(times[idx])
        cmd = [
            "ffmpeg",
            "-v",
            "error",
            "-n",
            "-f",
            "image2pipe",
            "-framerate",
            "30",
            "-c:v",
            "mjpeg",
            "-i",
            "pipe:0",
            "-an",
            "-c:v",
            "libx264",
            "-threads",
            "4",
            "-preset",
            "veryfast",
            "-crf",
            "17",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(root / (name + ".mp4")),
        ]
        with (
            (root / (name + ".mjpg")).open("rb") as f,
            subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc,
        ):
            for i in idx:
                _, offset, length = table[i]
                f.seek(offset)
                buf = f.read(length)
                if len(buf) != length:
                    raise RuntimeError("Missing bytes")
                proc.stdin.write(buf)
            proc.stdin.close()
            if proc.wait():
                raise RuntimeError("Encode failed")
    with (root / "sync.csv").open("w") as f:
        writer = csv.writer(f)
        writer.writerow(["tick_ns", "front_ns", "left_ns", "right_ns"])
        writer.writerows(zip(ticks, *stamps, strict=True))
    print(
        "frames",
        len(ticks),
        "max timestamp spread ms",
        float(np.ptp(stamps, axis=0).max()) / 1e6,
    )


if __name__ == "__main__":
    main(Path(sys.argv[1]))
