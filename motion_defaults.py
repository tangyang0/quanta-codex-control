"""Timing for free-space targets and individual gripper actions."""

import time

FREE_AIR_MPS = 0.30
HZ = 200
GRIP_SECONDS = 0.50


def actuate(send, check, *, clock=time.monotonic, sleep=time.sleep):
    """Smooth ramp, reserving the final 100 ms for feedback inside the budget."""
    start = clock()
    ramp = GRIP_SECONDS - 0.10
    tick = 0
    while True:
        check()
        elapsed = clock() - start
        if elapsed >= GRIP_SECONDS:
            raise TimeoutError("gripper command deadline missed")
        u = min(elapsed / ramp, 1.0)
        if send(u * u * (3 - 2 * u)) or u >= 1.0:
            break
        tick = max(tick + 1, int((clock() - start) * HZ) + 1)
        delay = start + tick / HZ - clock()
        if delay > 0:
            sleep(delay)
    while True:
        check()
        remaining = start + GRIP_SECONDS - clock()
        if remaining <= 0:
            return
        sleep(min(0.01, remaining))
