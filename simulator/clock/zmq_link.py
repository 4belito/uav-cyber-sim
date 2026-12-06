"""
ZeroMQ links that are complete at every clock step (seeded runs only).

A UDP or TCP send on loopback has reached the receiver's socket when it
returns; a ZeroMQ send has not: ZeroMQ's own I/O thread writes it out later, on
wall time. So "everything sent in ACT is drained in the next DRAIN" does not
hold by itself on a ZeroMQ link. These wrappers make it hold with the standard
channel-flush technique: the sender ends each ACT with an `EpochMark`, and the
receiver's drain reads until it has the mark of the step before. ZeroMQ keeps
order on a link, so everything sent before the mark has arrived.

PUB/SUB drops what is published before a subscription has reached the
publisher. Before the clock starts, a sender therefore repeats `Sync` from a
background thread, and a receiver joins the clock only once a `Sync` (or
anything) has arrived: from then on nothing is dropped. The repeats back off
(10 ms up to 1 s), so a long wait before the clock starts cannot fill ZeroMQ's
queues (its high-water mark), which would drop real messages later.
"""

from __future__ import annotations

import threading
import time
from dataclasses import dataclass
from typing import TYPE_CHECKING, Generic, TypeVar, cast

import zmq

from simulator.clock.conductor import ClockStalled

if TYPE_CHECKING:
    from collections.abc import Callable

_SYNC_FIRST_S = 0.01
_SYNC_MAX_S = 1.0
_POLL_MS = 50


@dataclass(frozen=True)
class Sync:
    """Pre-clock probe: proves the subscription is live."""


@dataclass(frozen=True)
class EpochMark:
    """End of a sender's ACT at sim time `time_us`; `closed`: no more will come."""

    time_us: int
    closed: bool = False


class EpochSender:
    """Send side of a stepped ZeroMQ link (PUB or PUSH-like sockets)."""

    def __init__(self, sock: zmq.Socket[bytes]) -> None:
        self._sock = sock
        self._sync_stop = threading.Event()
        self._sync_thread: threading.Thread | None = None

    def start_sync(self) -> None:
        """Repeat `Sync` in the background until `stop_sync` (before the clock)."""
        self._sync_stop.clear()

        def run() -> None:
            every = _SYNC_FIRST_S
            while not self._sync_stop.is_set():
                try:
                    self._sock.send_pyobj(Sync())  # type: ignore[no-untyped-call]
                except zmq.Again:
                    pass
                self._sync_stop.wait(every)
                every = min(2 * every, _SYNC_MAX_S)

        self._sync_thread = threading.Thread(target=run, daemon=True)
        self._sync_thread.start()

    def stop_sync(self) -> None:
        """Stop the `Sync` thread; the socket is then the caller's alone."""
        self._sync_stop.set()
        if self._sync_thread is not None:
            self._sync_thread.join()
            self._sync_thread = None

    def send(self, obj: object) -> None:
        """Send one payload object."""
        self._sock.send_pyobj(obj)  # type: ignore[no-untyped-call]

    def mark(self, time_us: int) -> None:
        """End this ACT: everything sent so far belongs to step `time_us`."""
        self._sock.send_pyobj(EpochMark(time_us))  # type: ignore[no-untyped-call]

    def close_link(self, time_us: int) -> None:
        """Tell the receiver nothing more will come (the sender is leaving)."""
        self._sock.send_pyobj(EpochMark(time_us, closed=True))  # type: ignore[no-untyped-call]


T = TypeVar("T")


class EpochReceiver(Generic[T]):
    """
    Receive side of a stepped ZeroMQ link with exactly one sender.

    `T` is the payload type its one sender sends. It is trusted, not checked
    (typing only: no runtime cost).
    """

    def __init__(
        self,
        sock: zmq.Socket[bytes],
        name: str,
        stall_timeout_s: float = 60.0,
    ) -> None:
        self._sock = sock
        self._name = name
        self._stall_timeout_s = stall_timeout_s
        self._closed = False
        self._marked_us = -1  # latest mark received
        self._early: list[T] = []  # payload heard by `wait_sync`

    @property
    def closed(self) -> bool:
        """True once the sender has said it will send nothing more."""
        return self._closed

    def wait_sync(self, stopping: Callable[[], bool] = lambda: False) -> bool:
        """
        Block (wall time, before the clock) until the sender is heard.

        Return True once it is, False if `stopping()` turned true first.
        """
        while not stopping():
            if self._sock.poll(_POLL_MS, zmq.POLLIN):
                self._take(self._early)  # kept for the first `drain`
                return True
        return False

    def drain(self, prev_act_us: int | None) -> list[T]:
        """
        Return every payload the sender sent up to its ACT at `prev_act_us`.

        `None` (the first step: no ACT has run yet) takes only what is already
        queued. `Sync` probes are dropped. Reading stops at the mark, though
        nothing can follow it yet: the sender sends only in ACT.
        """
        out, self._early = self._early, []
        if prev_act_us is None or self._closed:
            while self._sock.poll(0, zmq.POLLIN):
                self._take(out)
            return out
        deadline = time.monotonic() + self._stall_timeout_s
        while self._marked_us < prev_act_us and not self._closed:
            if self._sock.poll(_POLL_MS, zmq.POLLIN):
                self._take(out)
            elif time.monotonic() > deadline:
                raise ClockStalled(f"{self._name}: no step mark for t={prev_act_us}us")
        return out

    def _take(self, out: list[T]) -> None:
        obj: object = self._sock.recv_pyobj()  # type: ignore[no-untyped-call]
        if isinstance(obj, EpochMark):
            self._marked_us = max(self._marked_us, obj.time_us)
            self._closed = self._closed or obj.closed
        elif not isinstance(obj, Sync):
            out.append(cast("T", obj))
