"""
Process-wide time source for decisions: the wall clock, or the conductor's sim time.

Code that decides *when* to do something (retry intervals, periodic sends)
asks this module instead of `time` directly. In a free-running run nothing is
installed and it is exactly the wall clock it always was. In a seeded run the
process installs its `ClockClient`, and the same code then follows sim time, so
what happens at which step depends only on the scenario and the seed.
"""

from __future__ import annotations

import time
from typing import TYPE_CHECKING, Protocol

from pymavlink import mavutil

if TYPE_CHECKING:
    from simulator.clock.client import ClockClient

_client: ClockClient | None = None


class PeriodicEvent(Protocol):
    """Fixed-frequency trigger, as `pymavlink.mavutil.periodic_event`."""

    def trigger(self) -> bool:
        """Return True when the event is due (and restart its period)."""
        ...


def install(client: ClockClient) -> None:
    """Make this process follow `client`'s sim time from now on."""
    global _client
    _client = client


def installed() -> ClockClient | None:
    """Return the installed clock, or None in a free-running process."""
    return _client


def monotonic() -> float:
    """Return seconds on a monotonic clock: sim time when seeded, else wall time."""
    if _client is None:
        return time.monotonic()
    return _client.now_s


class _SimPeriodicEvent:
    """`mavutil.periodic_event` on sim time: first due one period after creation."""

    def __init__(self, frequency: float) -> None:
        self.period = 1.0 / float(frequency)
        self.last_time = monotonic()

    def trigger(self) -> bool:
        now = monotonic()
        if self.last_time + self.period <= now:
            self.last_time = now
            return True
        return False


def periodic_event(frequency: float) -> PeriodicEvent:
    """Return a fixed-frequency trigger on this process's clock."""
    if _client is None:
        return mavutil.periodic_event(frequency)  # type: ignore[no-any-return]
    return _SimPeriodicEvent(frequency)


def wait_timeout(seconds: float) -> float:
    """
    Return how long a blocking wait for another thread's update may block.

    Free-running: `seconds`, unchanged. Seeded: 0, because the update comes
    from this same thread in a later clock step, so blocking could only stall
    every process of the run, never let the update in.
    """
    return seconds if _client is None else 0.0
