"""
The conductor: the one clock every process of a run follows.

It implements conservative time management (HLA-style time-advance
request/grant). Sim time advances in epochs of `step_us`; each epoch has three
barrier phases (see `Phase`):

1. ADVANCE — every SIMULATOR participant (SITL, Gazebo) runs to `T + step`.
2. DRAIN — every SOFTWARE participant reads all of its pending input.
3. ACT — every SOFTWARE participant handles that input and sends its outputs.

A phase is granted only once the previous one is reported done by everyone, so
what each process sees, and when in sim time, depends only on the scenario and
the seed, never on OS scheduling. The wall clock only *paces* the run (sim time
keeps up with wall time x `speedup`) and *guards* it (a silent participant
aborts the run with `ClockStalled`); neither can change a result.
"""

from __future__ import annotations

import logging
import socket
import threading
import time
from dataclasses import dataclass
from typing import TYPE_CHECKING

from simulator.clock.protocol import PHASES_OF, ClockMsg, Kind, Phase, Role

if TYPE_CHECKING:
    from collections.abc import Mapping

_POLL_S = 0.05  # recv timeout: how often `stop()` and the timers are checked


class ClockStalled(RuntimeError):
    """A participant stopped answering the clock: the run cannot go on."""


@dataclass(frozen=True)
class ClockSettings:
    """
    How the conductor steps and paces a run.

    * `step_us` — epoch length in sim microseconds. Every message hop between
      processes takes exactly one epoch of sim time.
    * `speedup` — pace sim time to wall time x `speedup`; `None` runs as fast as
      the participants allow. Pacing never changes results.
    * `join_timeout_s` — wall seconds to wait for every participant's HELLO.
    * `stall_timeout_s` — wall seconds a phase may wait on a participant.
    * `resend_s` — wall seconds before an unanswered GRANT is sent again.
    * `stop_departed_simulators` — send a SIMULATOR participant STOP as soon as
      it leaves, not only at the end of the run. Needed when simulators share
      one world (Gazebo): a SITL left at its gate would hold that world.
    """

    step_us: int = 10_000
    speedup: float | None = 1.0
    join_timeout_s: float = 120.0
    stall_timeout_s: float = 30.0
    resend_s: float = 0.5
    stop_departed_simulators: bool = False

    def __post_init__(self) -> None:
        if self.step_us <= 0:
            raise ValueError("step_us must be positive")
        if self.speedup is not None and self.speedup <= 0:
            raise ValueError("speedup must be positive (or None for unpaced)")


class Conductor:
    """Barrier clock for a fixed set of participants (see the module docstring)."""

    def __init__(
        self,
        expected: Mapping[int, Role],
        port: int = 0,
        settings: ClockSettings | None = None,
        host: str = "127.0.0.1",
    ) -> None:
        self.settings = settings or ClockSettings()
        self._expected = dict(expected)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.bind((host, port))
        self._sock.settimeout(_POLL_S)
        self._addrs: dict[int, tuple[str, int]] = {}
        self._active: dict[int, Role] = {}
        self._now_us = 0
        self._stop = threading.Event()
        self._departed: list[int] = []  # in the order they left
        self._evicted: set[int] = set()  # leave once the current phase is done

    @property
    def address(self) -> tuple[str, int]:
        """The (host, port) participants send to."""
        host, port = self._sock.getsockname()[:2]
        return str(host), int(port)

    @property
    def now_us(self) -> int:
        """Sim time (us) every participant has completed."""
        return self._now_us

    def stop(self) -> None:
        """Ask `run` to end at the next phase boundary (thread-safe)."""
        self._stop.set()

    def _depart(self, pid: int) -> None:
        self._active.pop(pid, None)
        if pid not in self._departed:
            self._departed.append(pid)
            if (
                self.settings.stop_departed_simulators
                and self._expected.get(pid) is Role.SIMULATOR
            ):
                # Its time no longer matters: let it go. A Gazebo SITL then
                # releases its lockstep plugin, which would else hold the
                # shared world (an evicted SITL sits at its gate).
                self._send(ClockMsg(Kind.STOP, pid=0, time_us=self._now_us), pid)

    def _answer_departed(self, start: int, addr: tuple[str, int]) -> None:
        """Send `addr` every departure from index `start` on (`ASK_DEPARTED`)."""
        for index in range(start, len(self._departed)):
            msg = ClockMsg(Kind.DEPARTED, pid=self._departed[index], time_us=index)
            self._sock.sendto(msg.pack(), addr)

    def close(self) -> None:
        """Release the socket."""
        self._sock.close()

    def run(self, until_us: int | None = None) -> None:
        """
        Join every expected participant, then step epochs until stopped.

        Ends when `stop()` is called, `until_us` is reached, or every participant
        has left; participants are then told STOP. Raises `ClockStalled` if a
        participant never joins or stops answering.
        """
        try:
            self._join()
            wall0 = time.monotonic()
            while self._active and not self._stop.is_set():
                if until_us is not None and self._now_us >= until_us:
                    break
                target = self._now_us + self.settings.step_us
                for phase in Phase:
                    self._run_phase(phase, target)
                    if self._stop.is_set():
                        break
                else:
                    self._now_us = target
                    self._pace(wall0)
        finally:
            self._broadcast_stop()

    # -- phases ------------------------------------------------------------

    def _join(self) -> None:
        missing = set(self._expected)
        deadline = time.monotonic() + self.settings.join_timeout_s
        while missing and not self._stop.is_set():
            if time.monotonic() > deadline:
                raise ClockStalled(f"participants never joined: {sorted(missing)}")
            received = self._recv()
            if received is None:
                continue
            msg, addr = received
            if msg.kind is Kind.HELLO:
                if msg.pid not in self._expected:
                    logging.warning(f"Clock: ignoring unknown participant {msg.pid}")
                    continue
                self._addrs[msg.pid] = addr
                if msg.pid in missing:
                    missing.discard(msg.pid)
                    self._active[msg.pid] = self._expected[msg.pid]
            elif msg.kind in (Kind.BYE, Kind.EVICT) and msg.pid in self._expected:
                missing.discard(msg.pid)  # left before the first epoch
                self._depart(msg.pid)
        logging.debug(f"Clock: {len(self._active)} participants joined")

    def _run_phase(self, phase: Phase, target: int) -> None:
        pending = {
            pid for pid, role in self._active.items() if phase in PHASES_OF[role]
        }
        # `pid` of a GRANT: how many have left before this phase (see protocol).
        n_departed = len(self._departed)
        grant = ClockMsg(Kind.GRANT, pid=n_departed, time_us=target, phase=phase)
        for pid in pending:
            self._send(grant, pid)
        last_sent = time.monotonic()
        waiting_since = last_sent
        while pending and not self._stop.is_set():
            now = time.monotonic()
            if now - waiting_since > self.settings.stall_timeout_s:
                raise ClockStalled(
                    f"no {phase.name} report for t={target}us from {sorted(pending)}"
                )
            if now - last_sent > self.settings.resend_s:
                for pid in pending:
                    self._send(grant, pid)
                last_sent = now
            received = self._recv()
            if received is None:
                continue
            msg, addr = received
            if msg.kind is Kind.ASK_DEPARTED:
                self._answer_departed(msg.time_us, addr)
            elif msg.kind is Kind.REPORT:
                if msg.phase is phase and msg.time_us >= target:
                    pending.discard(msg.pid)
            elif msg.kind is Kind.BYE and msg.pid in self._expected:
                self._depart(msg.pid)
                pending.discard(msg.pid)
            elif msg.kind is Kind.EVICT and msg.pid in self._active:
                # It may still be running this phase: wait for its report,
                # then drop it, so it never stops halfway through a step.
                self._evicted.add(msg.pid)
        for pid in sorted(self._evicted):
            self._depart(pid)
        self._evicted.clear()

    def _pace(self, wall0: float) -> None:
        speedup = self.settings.speedup
        if speedup is None:
            return
        ahead = wall0 + self._now_us / 1e6 / speedup - time.monotonic()
        if ahead > 0:
            self._stop.wait(ahead)

    # -- transport ---------------------------------------------------------

    def _recv(self) -> tuple[ClockMsg, tuple[str, int]] | None:
        try:
            data, addr = self._sock.recvfrom(64)
        except TimeoutError:
            return None
        except OSError:
            return None  # socket closed under us by `close()`
        try:
            return ClockMsg.unpack(data), (str(addr[0]), int(addr[1]))
        except ValueError as exc:
            logging.warning(f"Clock: dropping malformed datagram: {exc}")
            return None

    def _send(self, msg: ClockMsg, pid: int) -> None:
        addr = self._addrs.get(pid)
        if addr is not None:
            self._sock.sendto(msg.pack(), addr)

    def _broadcast_stop(self) -> None:
        stop = ClockMsg(Kind.STOP, pid=0, time_us=self._now_us)
        for pid in self._addrs:
            try:
                self._send(stop, pid)
            except OSError:
                pass
