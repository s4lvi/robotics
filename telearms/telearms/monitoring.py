from __future__ import annotations

import time
from contextlib import contextmanager
from typing import Iterator


@contextmanager
def rate_limiter(hz: float) -> Iterator[None]:
    """Context manager that limits loop rate to ``hz``."""

    if hz <= 0:
        yield
        return

    period = 1.0 / hz
    last = time.monotonic()
    try:
        yield
    finally:
        now = time.monotonic()
        remaining = period - (now - last)
        if remaining > 0:
            time.sleep(remaining)
