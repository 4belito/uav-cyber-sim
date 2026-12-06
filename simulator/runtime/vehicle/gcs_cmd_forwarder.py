"""Forwards whitelisted MAVLink commands received from the GCS to ArduPilot SITL."""

from __future__ import annotations

import logging
import threading
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from pymavlink.dialects.v20.ardupilotmega import MAVLink_message

    from simulator.helpers.connections import MAVConnection

# Message types the GCS is permitted to send to the vehicle.
# Heartbeats and acknowledgements are excluded — Logic manages those independently.
GCS_FORWARD_TYPES: frozenset[str] = frozenset(
    {
        "MISSION_COUNT",
        "MISSION_ITEM_INT",
        "MISSION_ITEM",
        "MISSION_REQUEST_LIST",
        "MISSION_CLEAR_ALL",
        "MISSION_ACK",
        "COMMAND_LONG",
        "COMMAND_INT",
        "SET_MODE",
        # Copter guided go-to (GCS interventions) sends position targets.
        "SET_POSITION_TARGET_GLOBAL_INT",
    }
)


class GCSCommandForwarder(threading.Thread):
    """Forward whitelisted MAVLink commands from the GCS to SITL."""

    def __init__(self, src_conn: MAVConnection, dst_conn: MAVConnection) -> None:
        super().__init__(daemon=True)
        self.src_conn = src_conn
        self.dst_conn = dst_conn
        self._stop_event = threading.Event()
        self._inbox: list[MAVLink_message] = []  # seeded runs: DRAIN -> ACT

    def run(self) -> None:
        """Forward permitted GCS commands until asked to stop."""
        while not self._stop_event.is_set():
            try:
                msg = self.src_conn.recv_match(blocking=True, timeout=0.1)
                if msg is None:
                    continue
                self._forward(msg)
            except Exception as exc:
                logging.error("GCSCommandForwarder error: %s", exc)

    def drain(self) -> None:
        """Seeded runs: read every command received so far (no sends)."""
        while (msg := self.src_conn.recv_match(blocking=False)) is not None:
            self._inbox.append(msg)

    def act(self, now_s: float) -> None:
        """Seeded runs: forward what `drain` read, as `run` would have."""
        inbox, self._inbox = self._inbox, []
        for msg in inbox:
            try:
                self._forward(msg)
            except Exception as exc:
                logging.error("GCSCommandForwarder error: %s", exc)

    def _forward(self, msg: MAVLink_message) -> None:
        if msg.get_type() in GCS_FORWARD_TYPES:
            logging.info("GCS→SITL forwarding %s", msg.get_type())
            self.dst_conn.mav.send(msg)

    def stop(self) -> None:
        """Stop the worker and close its GCS command connection."""
        self._stop_event.set()
        self.join()
        self.src_conn.close()
