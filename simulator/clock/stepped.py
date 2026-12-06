"""
Run a process as a set of components stepped by the simulation clock.

In a seeded run every software process (Logic, GCS, Oracle, ADS-B injector) is
a list of `Stepped` components under one `run_stepped` loop, instead of threads
that block on sockets and sleep. Each epoch:

* `drain()` on every component — read all pending input into local state,
  **send nothing** (no one sends during DRAIN, so the input set is exact);
* `act(now_s)` on every component, in list order — handle that input, decide,
  send. `now_s` is sim time; use it for every timeout and schedule.

A message sent in one epoch's ACT is drained in the next epoch, so each hop
between processes takes exactly one clock step of sim time.
"""

from __future__ import annotations

from typing import TYPE_CHECKING, Protocol

from simulator.clock.protocol import Phase

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence

    from simulator.clock.client import ClockClient


class Stepped(Protocol):
    """A component of a software process, stepped by the clock."""

    def drain(self) -> None:
        """Read every pending input; never send."""
        ...

    def act(self, now_s: float) -> None:
        """Handle drained input at sim time `now_s`, and send outputs."""
        ...


def _never() -> bool:
    return False


def run_stepped(
    clock: ClockClient,
    parts: Sequence[Stepped],
    finished: Callable[[], bool] = _never,
) -> None:
    """
    Step `parts` until the run stops or `finished()` turns true after an ACT.

    The participant always leaves the barrier on the way out, an exception
    included, so a crashed process never stalls the rest of the run.
    """
    clock.join()
    try:
        while clock.wait(Phase.DRAIN):
            for part in parts:
                part.drain()
            clock.report(Phase.DRAIN)
            if not clock.wait(Phase.ACT):
                return
            for part in parts:
                part.act(clock.now_s)
            if finished():
                return
            clock.report(Phase.ACT)
    finally:
        clock.leave()
