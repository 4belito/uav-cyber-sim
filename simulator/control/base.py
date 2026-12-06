"""
Runtime side of GCS controllers: what a GCS process drives besides monitoring.

A `Controller` receives the telemetry of the vehicles it `watches` (`feed`) and
is advanced by `tick` after each of their messages, and at least every
`tick_interval_s` when their links are quiet: a GCS monitor thread waits for
telemetry no longer than `poll_timeout` of its vehicle's controllers. Each
controller states its own cadence, so the GCS needs no knowledge of what it
drives.

Controllers are built in the GCS process from their `ControllerSpec`s, in the
order they were added to the `SimGCS`, into one `GCSContext`; a controller finds
one built before it (its dependency) with `GCSContext.find`.
"""

from __future__ import annotations

import math
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, TypeVar

if TYPE_CHECKING:
    from collections.abc import Sequence

    import pymavlink.dialects.v20.ardupilotmega as mavlink

    from simulator.control.spec import ControllerSpec
    from simulator.helpers.connections import MAVConnection
    from simulator.helpers.coordinates import GRA

# How long a monitor thread with nothing to tick waits for telemetry: it bounds
# how fast the thread notices a shutdown, nothing else.
IDLE_POLL_S = 1.0

C = TypeVar("C", bound="Controller")


class Controller(ABC):
    """A GCS-side controller (see the module docstring)."""

    @property
    @abstractmethod
    def watches(self) -> frozenset[int]:
        """Return the sysids whose telemetry this controller receives."""

    @property
    def tick_interval_s(self) -> float:
        """Return the longest it may go without a `tick` (s); `inf`: never needed."""
        return math.inf

    @abstractmethod
    def feed(self, sysid: int, msg: mavlink.MAVLink_message) -> None:
        """Take one telemetry message from watched vehicle `sysid`."""

    def tick(self, sysid: int) -> None:  # noqa: B027 — optional hook
        """Advance the controller for `sysid` (called from its monitor thread)."""

    def stop(self) -> None:  # noqa: B027 — optional hook
        """Release resources (threads, processes) when the GCS closes."""


@dataclass
class GCSContext:
    """
    What a GCS process offers the controllers it builds.

    - `name` / `gra_origin` — the GCS's name and the run's geodetic origin.
    - `sysids` — every vehicle the GCS monitors.
    - `cmd_conns` — command links of the vehicles it owns (only those).
    - `controllers` — the controllers built so far, in build order.
    - `seeded` — the GCS runs on the conductor's clock (a seeded run): its
      controllers are only advanced by `tick`, from one clocked loop, and
      must not act on their own threads.
    """

    name: str
    gra_origin: GRA
    sysids: list[int]
    cmd_conns: dict[int, MAVConnection]
    seeded: bool = False
    controllers: list[Controller] = field(default_factory=list[Controller])

    def add(self, spec: ControllerSpec) -> Controller:
        """Build `spec` against this context and register it for later `find`s."""
        controller = spec.make(self)
        self.controllers.append(controller)
        return controller

    def find(self, cls: type[C]) -> C | None:
        """Return the first controller built so far that is a `cls`, if any."""
        return next((c for c in self.controllers if isinstance(c, cls)), None)

    def cmd_conn(self, sysid: int, what: str) -> MAVConnection:
        """Return `sysid`'s command link; `ValueError` if this GCS doesn't own it."""
        conn = self.cmd_conns.get(sysid)
        if conn is None:
            raise ValueError(
                f"{what}: GCS {self.name!r} must own vehicle {sysid} to command it"
            )
        return conn

    def watching(self, sysid: int) -> list[Controller]:
        """Return the controllers that receive `sysid`'s telemetry."""
        return [c for c in self.controllers if sysid in c.watches]


def poll_timeout(controllers: Sequence[Controller]) -> float:
    """Return how long to block on telemetry so every controller ticks in time."""
    return min([IDLE_POLL_S, *(c.tick_interval_s for c in controllers)])
