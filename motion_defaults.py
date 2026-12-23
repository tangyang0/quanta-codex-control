"""Timing for free-space targets and individual gripper actions."""

import time

FREE_AIR_MPS = 0.30
HZ = 200
GRIP_SECONDS = 0.50


def actuate(send, check, *, travel=0.0, clock=time.monotonic, sleep=time.sleep):
    """Scale stroke duration and reserve 100 ms for endpoint feedback."""
    start = clock()
    ramp = (GRIP_SECONDS - 0.10) * max(1.0, abs(travel) / 0.31)
    duration = ramp + 0.10
    tick = 0
    while True:
        check()
        elapsed = clock() - start
        if elapsed >= duration:
            raise TimeoutError("gripper command deadline missed")
        u = min(elapsed / ramp, 1.0)
        fraction = u * u * (3 - 2 * u)
        if send(fraction) or u >= 1.0:
            break
        tick = max(tick + 1, int((clock() - start) * HZ) + 1)
        delay = start + tick / HZ - clock()
        if delay > 0:
            sleep(delay)
    while True:
        check()
        remaining = start + duration - clock()
        if remaining <= 0:
            return
        sleep(min(0.01, remaining))
