"""Offline three-view / encoder time alignment. No robot API calls."""

import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from box import fk


def align(joints, ticks, arms):
    stamps = joints[:, 0].astype(np.int64)
    if (
        len(stamps) < 2
        or len(ticks) < 2
        or not np.isfinite(joints).all()
        or np.any(np.diff(stamps) <= 0)
        or np.any(np.diff(ticks) <= 0)
    ):
        raise ValueError("Invalid telemetry")
    hi = np.clip(np.searchsorted(stamps, ticks), 1, len(stamps) - 1)
    idx = np.where(ticks - stamps[hi - 1] <= stamps[hi] - ticks, hi - 1, hi)
    lag = np.abs(ticks - stamps[idx])
    if lag.max() > 40_000_000 or np.diff(stamps).max() > 80_000_000:
        raise ValueError("Missing joint samples")
    values = joints[idx, 1:]
    positions = (
        np.array(
            [
                np.r_[fk(v[:6], arms["left"])[0], fk(v[6:12], arms["right"])[0]]
                for v in values
            ]
        )
        * 1000
    )
    return lag, positions, values


def main(path):
    if not (path / "complete").is_file():
        raise RuntimeError("Recording incomplete")
    arms = json.loads((path / "geometry.json").read_text())
    joints = np.loadtxt(path / "joints.csv", delimiter=",", skiprows=1, ndmin=2)
    ticks = np.loadtxt(
        path / "sync.csv", delimiter=",", dtype=np.int64, skiprows=1, ndmin=2
    )[:, 0]
    lag, p, q = align(joints, ticks, arms)
    n = min(12, len(p) // 3)
    if n < 3:
        raise ValueError("Insufficient recording")
    start = np.median(p[:n], axis=0)
    delta = p - start
    with (path / "tcp_mm.csv").open("w") as f:
        w = csv.writer(f)
        w.writerow(
            [
                "tick_ns",
                "sync_error_ms",
                "lx",
                "ly",
                "lz",
                "rx",
                "ry",
                "rz",
                "right_delta_z_mm",
                "left_grip_rad",
                "right_grip_rad",
            ]
        )
        for t, err, xyz, d, v in zip(ticks, lag, p, delta, q, strict=True):
            w.writerow([t, err / 1e6, *xyz, d[5], *v[-2:]])
    print(
        json.dumps(
            {
                "frames": len(ticks),
                "max_sync_error_ms": lag.max() / 1e6,
                "net_right_mm": np.median(delta[-n:, 3:], axis=0).round(4).tolist(),
                "max_right_change_mm": float(
                    np.linalg.norm(delta[:, 3:], axis=1).max()
                ),
                "max_left_change_mm": float(np.linalg.norm(delta[:, :3], axis=1).max()),
            }
        )
    )


if __name__ == "__main__":
    main(Path(sys.argv[1]))
