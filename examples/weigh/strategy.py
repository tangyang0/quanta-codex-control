"""Offline dosing decisions. Batches are (picks since previous weighing, cumulative net g)."""

import argparse
import json
import math
import statistics
from experience import recall
from settings import MODELS, ROOT
from . import led


def stable_net(readings, *, tare_g=0.0, spread_g=0.02):
    """Use the latest three independent windows. Preserve sign, reject incomplete digits."""
    if len(readings) < 3:
        return None
    try:
        values = [float(x) for x in readings[-3:]]
    except (TypeError, ValueError):
        return None
    if (
        not all(map(math.isfinite, values))
        or max(values) - min(values) > spread_g + 1e-9
    ):
        return None
    return round(statistics.median(values) - tare_g, 6)


def _yields(batches):
    previous = 0.0
    for count, net in batches:
        if count < 1 or int(count) != count or not math.isfinite(net):
            raise ValueError(
                "Each batch needs a positive pick count and measured net grams"
            )
        yield (net - previous) / count
        previous = net


def previous_runs(profile, setup, *, root=ROOT):
    """Only pull compatible, completed cases with observed batch weights."""
    if not profile or not setup:
        return []
    return [
        c["facts"]["batches"]
        for c in recall("weigh", profile, setup, root=root)
        if c["outcome"] == "completed" and c["facts"].get("batches")
    ]


def recommend(batches=(), *, prior=(), target_g=20, tolerance_g=2):
    """Estimate a batch count given a zeroed scale. Never send robot commands."""
    lower, upper = target_g - tolerance_g, target_g + tolerance_g
    if not (0 < lower <= upper < math.inf):
        raise ValueError("Use a positive target range")
    current = list(_yields(batches))
    net = batches[-1][1] if current else 0.0
    result = {"net_g": net, "picks": 0}
    if net > upper:
        return dict(result, action="overweight")
    if net >= lower:
        return dict(result, action="in_range")
    if current and current[-1] <= 0:
        return dict(result, action="inspect_pick")
    past = [run for run in prior if run]
    if not current and not past:
        return dict(result, action="sample", picks=1)
    # Adapt to this run. Historical runs only initialize the mean and inform
    # how much headroom to reserve for a heavier batch.
    source = [batches] if current else past
    mean = sum(run[-1][1] for run in source) / sum(n for run in source for n, _ in run)
    high = max([*current, *(v for run in past for v in _yields(run))])
    if mean <= 0 or high <= 0:
        return dict(result, action="sample", picks=1)
    needed = math.ceil((lower - net) / mean - 1e-9)
    affordable = math.floor((upper - net) / high + 1e-9)
    count = min(max(1, needed), affordable)
    if not past and len(current) == 1:
        # A nearly empty first pinch once yielded just 0.16 g. Grow geometrically
        # between the observed sample size and the estimated remaining count.
        count = min(count, math.ceil(math.sqrt(batches[0][0] * count)))
    return dict(
        result,
        action="dose" if count else "smaller_pick",
        picks=count,
        mean_g=round(mean, 4),
        high_batch_mean_g=round(high, 4),
        predicted_g=round(net + mean * count, 3),
    )


def observe(readings, picks, *, batches=(), tare_g=0, spread_g=0.02, **options):
    """Incorporate a new measurement after the claw has cleared the scale."""
    net = stable_net(readings, tare_g=tare_g, spread_g=spread_g)
    if net is None:
        return {"action": "read_again", "picks": 0}
    if not picks:
        if batches:
            raise ValueError("Use the number of new picks since the last batch")
        if net != 0:
            return {"action": "check_tare", "picks": 0, "net_g": net}
        return recommend(**options)
    return recommend([*batches, (picks, net)], **options)


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--profile", choices=MODELS)
    cli.add_argument("--setup", help="Only with --profile, selects prior results")
    cli.add_argument(
        "--batch",
        nargs=2,
        action="append",
        default=[],
        metavar=("COUNT", "NET_G"),
        help="Earlier completed batch in this run, cumulative net grams",
    )
    inputs = cli.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--stream", help="Front MJPEG or saved JPEG stream")
    inputs.add_argument("--readings", nargs=3, help="Current scale readings in grams")
    cli.add_argument("--roi", nargs=4, type=int, default=led.DISPLAY_ROI)
    cli.add_argument(
        "--picks", type=int, default=0, help="New picks, or 0 for the empty scale"
    )
    cli.add_argument("--tare-g", type=float, default=0)
    cli.add_argument("--spread-g", type=float, default=0.02)
    cli.add_argument("--target-g", type=float, default=20)
    cli.add_argument("--tolerance-g", type=float, default=2)
    args = cli.parse_args()
    readings = (
        args.readings
        if args.stream is None
        else [led.read(g) for g in led.latest(args.stream, args.roi)]
    )
    prior = previous_runs(args.profile, args.setup)
    decision = observe(
        readings,
        args.picks,
        batches=[(int(n), float(g)) for n, g in args.batch],
        prior=prior,
        tare_g=args.tare_g,
        spread_g=args.spread_g,
        target_g=args.target_g,
        tolerance_g=args.tolerance_g,
    )
    print(
        json.dumps(
            dict(readings=readings, prior_runs=len(prior), **decision),
            ensure_ascii=False,
        )
    )


if __name__ == "__main__":
    main()
