"""How many worker processes a pool may start (#221).

``BRIXZLE_WORKERS`` caps every pool in the engine. The round loop sets it for designers, so five
designers probing their bricks at once do not each start one process per core; unset, the limit
is the CPU count."""
import os

ENV = "BRIXZLE_WORKERS"


def cpu_limit():
    """The CPU count, or ``BRIXZLE_WORKERS`` if it is set (an integer >= 1)."""
    cpus = os.cpu_count() or 1
    raw = os.environ.get(ENV)
    if raw is None or raw == "":
        return cpus
    try:
        n = int(raw)
    except ValueError:
        raise ValueError(f"{ENV} must be an integer >= 1, got {raw!r}") from None
    if n < 1:
        raise ValueError(f"{ENV} must be an integer >= 1, got {raw!r}")
    return n
