"""
Passive Remote ID eavesdropper for the man-in-the-middle.

The MITM shares the victim vehicle's ``port_offset``, so it can attach its own
SUB socket to the *same* ``ORC_RID`` endpoint the victim's logic already
listens on (the Oracle binds that port as a PUB, so extra subscribers are free).
This models the attacker overhearing the Remote ID broadcasts the compromised
drone receives — no cooperation from the Oracle is required.

The sniffer caches the beacon from the latest
:class:`~simulator.entities.riddata.RIDReception` per ``sysid`` so a pursuit
strategy can look up a moving target's claimed position on demand, mirroring
:meth:`~simulator.runtime.vehicle.rid_manager.RIDManager.get_latest`.

In a seeded run it has no thread: :meth:`clocked` turns the socket into an
epoch-flushed link, synced before the clock (:meth:`wait_sync`) and read once
per clock step (:meth:`drain`). The Oracle's PUB delivers its step marks to
every subscriber, so the sniffer reads exactly what the victim's Logic reads.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import TYPE_CHECKING

import zmq

from simulator.clock.zmq_link import EpochReceiver
from simulator.config import VehPort
from simulator.helpers.connections import create_zmq_socket

if TYPE_CHECKING:
    from collections.abc import Callable

    from simulator.entities.riddata import RIDData, RIDReception


class RIDSniffer:
    """Eavesdrop the victim's ``ORC_RID`` feed and cache the latest RID per sysid."""

    def __init__(self, port_offset: int) -> None:
        self._ctx = zmq.Context()
        self._sock = create_zmq_socket(self._ctx, zmq.SUB, VehPort.ORC_RID, port_offset)
        self._latest: dict[int, RIDData] = {}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        # Seeded runs only (built by `clocked`): the same socket, epoch-flushed.
        self._receiver: EpochReceiver[RIDReception] | None = None

    def start(self) -> None:
        """Begin receiving RID broadcasts in the background."""
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                reception: RIDReception = self._sock.recv_pyobj()  # type: ignore[assignment]
            except zmq.Again:
                time.sleep(0.001)
                continue
            except Exception as exc:  # pragma: no cover - defensive
                logging.error("MITM RID sniffer error: %s", exc)
                continue
            self._keep(reception)

    def _keep(self, reception: RIDReception) -> None:
        beacon = reception.beacon
        with self._lock:
            self._latest[beacon.sysid] = beacon

    # -- seeded runs: stepped by the clock ----------------------------------

    def clocked(self) -> None:
        """Read the feed on the clock from now on, instead of from `start`'s thread."""
        self._receiver = EpochReceiver(self._sock, "MITM RID sniffer")

    def wait_sync(self, stopping: Callable[[], bool]) -> bool:
        """Block (before the clock) until the Oracle's feed is heard."""
        return self._clocked_receiver().wait_sync(stopping)

    def drain(self, prev_act_us: int | None) -> None:
        """Keep every reception the Oracle sent up to its ACT at `prev_act_us`."""
        for reception in self._clocked_receiver().drain(prev_act_us):
            self._keep(reception)

    def _clocked_receiver(self) -> EpochReceiver[RIDReception]:
        if self._receiver is None:
            raise RuntimeError("RIDSniffer.clocked() was not called")
        return self._receiver

    def latest(self, sysid: int) -> RIDData | None:
        """Return the most recently overheard RID for ``sysid`` (or ``None``)."""
        with self._lock:
            return self._latest.get(sysid)

    def stop(self) -> None:
        """Stop the receive loop and release the socket and context."""
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=1.0)
        self._sock.close(linger=0)
        self._ctx.term()
