"""A participant's side of the simulation clock (see `conductor.py`)."""

from __future__ import annotations

import socket
import time
from typing import TYPE_CHECKING

from simulator.clock.conductor import ClockStalled
from simulator.clock.protocol import PHASES_OF, ClockMsg, Kind, Phase, Role

if TYPE_CHECKING:
    from collections.abc import Callable


def _never() -> bool:
    return False


class ClockClient:
    """
    Join the conductor's barrier, wait for grants, and report phases done.

    `now_us` is the sim time of the latest grant: for a SOFTWARE participant,
    the time every simulator has just reached. Lost datagrams are covered by
    resending the last message every `resend_s` wall seconds; a conductor
    silent for `stall_timeout_s` raises `ClockStalled`. `stopping` is polled
    while waiting: once true, `wait` returns False, so a process asked to stop
    (SIGTERM) still closes cleanly.

    `departed` is every participant that left before the latest grant: the
    same set in every run, read at any phase.
    """

    def __init__(
        self,
        conductor: tuple[str, int],
        pid: int,
        role: Role = Role.SOFTWARE,
        *,
        resend_s: float = 0.5,
        stall_timeout_s: float = 300.0,
        stopping: Callable[[], bool] = _never,
    ) -> None:
        self.pid = pid
        self.role = role
        self._conductor = conductor
        self._resend_s = resend_s
        self._stall_timeout_s = stall_timeout_s
        self._stopping = stopping
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind(("0.0.0.0", 0))
        self._sock.settimeout(resend_s)
        self._last_sent: ClockMsg | None = None
        self._done: tuple[Phase, int] | None = None  # latest phase reported done
        self._now_us = 0
        self._departed: list[int] = []  # in the order they left

    @property
    def now_us(self) -> int:
        """Sim time (us) of the latest grant."""
        return self._now_us

    @property
    def now_s(self) -> float:
        """Sim time (s) of the latest grant."""
        return self._now_us / 1e6

    @property
    def departed(self) -> frozenset[int]:
        """Participants that had left the clock when the latest phase was granted."""
        return frozenset(self._departed)

    def join(self) -> None:
        """Announce this participant; the first GRANT answers it."""
        self._send(ClockMsg(Kind.HELLO, pid=self.pid, role=self.role))

    def wait(self, phase: Phase) -> bool:
        """
        Block until `phase` is granted; return False once the run is over.

        A grant repeated for a phase already reported (the report was lost) is
        answered by resending the report.
        """
        if phase not in PHASES_OF[self.role]:
            raise ValueError(f"{self.role.name} does not take part in {phase.name}")
        silent_since = time.monotonic()
        while True:
            try:
                data = self._sock.recv(64)
            except TimeoutError:
                if self._stopping():
                    return False
                if time.monotonic() - silent_since > self._stall_timeout_s:
                    raise ClockStalled(f"conductor silent (participant {self.pid})")
                if self._last_sent is not None:
                    self._sock.sendto(self._last_sent.pack(), self._conductor)
                continue
            msg = ClockMsg.unpack(data)
            silent_since = time.monotonic()
            if msg.kind is Kind.STOP:
                return False
            if msg.kind is not Kind.GRANT:
                continue
            if self._done == (msg.phase, msg.time_us):
                if self._last_sent is not None:  # our report was lost
                    self._sock.sendto(self._last_sent.pack(), self._conductor)
                continue
            if msg.phase is not phase:
                raise RuntimeError(
                    f"participant {self.pid} waits for {phase.name}, "
                    f"granted {msg.phase.name}"
                )
            self._now_us = msg.time_us
            # A GRANT's `pid` counts the departures so far (see `protocol`).
            return self._learn_departures(msg.pid)

    def _learn_departures(self, count: int) -> bool:
        """Ask for departures until `count` are known; False if the run ended."""
        if len(self._departed) >= count:
            return True
        silent_since = time.monotonic()
        ask = ClockMsg(Kind.ASK_DEPARTED, pid=self.pid, time_us=len(self._departed))
        self._sock.sendto(ask.pack(), self._conductor)
        while len(self._departed) < count:
            try:
                data = self._sock.recv(64)
            except TimeoutError:
                if self._stopping():
                    return False
                if time.monotonic() - silent_since > self._stall_timeout_s:
                    raise ClockStalled(f"conductor silent (participant {self.pid})")
                ask = ClockMsg(
                    Kind.ASK_DEPARTED, pid=self.pid, time_us=len(self._departed)
                )
                self._sock.sendto(ask.pack(), self._conductor)
                continue
            msg = ClockMsg.unpack(data)
            silent_since = time.monotonic()
            if msg.kind is Kind.STOP:
                return False
            if msg.kind is Kind.DEPARTED and msg.time_us == len(self._departed):
                self._departed.append(msg.pid)
        return True

    def report(self, phase: Phase, time_us: int | None = None) -> None:
        """Report `phase` done up to `time_us` (default: the latest grant)."""
        t = self._now_us if time_us is None else time_us
        self._done = (phase, self._now_us)
        self._send(ClockMsg(Kind.REPORT, pid=self.pid, time_us=t, phase=phase))

    def leave(self) -> None:
        """Leave the barrier now (in place of this phase's report)."""
        self._sock.sendto(ClockMsg(Kind.BYE, pid=self.pid).pack(), self._conductor)

    def evict(self, pid: int) -> None:
        """
        Remove participant `pid` once it has finished the current phase.

        For retiring another process (e.g. a GCS ending a vehicle's SITL,
        Logic and injector): unlike `leave`, the conductor still waits for
        `pid`'s report of this phase, so it is never cut off mid-step. Kill it
        only from the next step on.
        """
        self._sock.sendto(ClockMsg(Kind.EVICT, pid=pid).pack(), self._conductor)

    def close(self) -> None:
        """Release the socket."""
        self._sock.close()

    def _send(self, msg: ClockMsg) -> None:
        self._last_sent = msg
        self._sock.sendto(msg.pack(), self._conductor)
