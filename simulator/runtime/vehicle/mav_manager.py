"""
Single MAVLink reader.
Reads from the connection and updates the shared vehicle state.
"""

from __future__ import annotations

import logging
import threading
import time
from typing import TYPE_CHECKING

from simulator.helpers.connections.mavlink.customtypes.rid_reception import (
    MAVLink_rid_reception_message,
)
from simulator.helpers.connections.mavlink.streams import (
    decode_unknown_message,
    make_json_safe,
)
from simulator.runtime.vehicle.state import SIM_EPOCH_NAME, VehicleState

if TYPE_CHECKING:
    from collections.abc import Sequence

    import pymavlink.dialects.v20.ardupilotmega as mavlink

    from simulator.entities.riddata import RIDReception
    from simulator.helpers.connections import MAVConnection
    from simulator.helpers.logging.data_logger import DataLogger

# SITL messages forwarded to the GCS telemetry channel.
_GCS_TELEMETRY_TYPES: frozenset[str] = frozenset(
    {
        "HEARTBEAT",
        "GLOBAL_POSITION_INT",
        "MISSION_CURRENT",
        "STATUSTEXT",
        "VFR_HUD",
        "ATTITUDE",
        "SYS_STATUS",
    }
)


class MAVLinkManager(threading.Thread):
    """
    MAVLink I/O manager.

    - Receives MAVLink messages (RX)
    - Sends MAVLink messages (TX)
    - Logs all traffic
    - Forwards telemetry to every GCS connection it was given (possibly none)
    """

    def __init__(
        self,
        conn: MAVConnection,
        data_logger: DataLogger,
        gcs_conns: Sequence[MAVConnection] = (),
    ) -> None:
        super().__init__(daemon=True)
        self.conn = conn
        self.state = VehicleState.create()
        self._stop_event = threading.Event()
        self.data_logger = data_logger
        self.gcs_conns = list(gcs_conns)
        # The router thread forwards telemetry on `gcs_conns` while the logic
        # loop may send its own reports (`send_to_gcs`); one writer at a time.
        self._gcs_lock = threading.Lock()
        self._epoch_logged = False
        # Seeded runs only: messages read in DRAIN, handled in ACT.
        self._inbox: list[tuple[mavlink.MAVLink_message, float]] = []

    def run(self) -> None:
        """Continuously read messages and update state until stopped."""
        while not self._stop_event.is_set():
            try:
                msg = self.conn.recv_match(blocking=True, timeout=0.1)
                time_received = time.time()
                if msg is None:
                    continue
                self._handle(msg, time_received)
            except Exception as exc:
                logging.error("Router failed: %s", exc)

    def drain(self) -> None:
        """Seeded runs: read every message SITL has sent so far (no sends)."""
        while (msg := self.conn.recv_match(blocking=False)) is not None:
            self._inbox.append((msg, time.time()))

    def act(self, now_s: float) -> None:
        """Seeded runs: handle what `drain` read, as `run` would have."""
        inbox, self._inbox = self._inbox, []
        for msg, time_received in inbox:
            try:
                self._handle(msg, time_received)
            except Exception as exc:
                logging.error("Router failed: %s", exc)

    def _handle(self, msg: mavlink.MAVLink_message, time_received: float) -> None:
        """Update state with one SITL message, forward it to the GCS, log it."""
        if msg.get_type().startswith("UNKNOWN"):
            msg = decode_unknown_message(msg)

        # Only the autopilot's HEARTBEAT (srcComponent 1) belongs in
        # state; ignore echoed GCS/logic beats routed back by ArduPilot.
        if msg.get_type() == "HEARTBEAT" and msg.get_srcComponent() != 1:
            return

        self.state.update(msg)
        if not self._epoch_logged:
            self._log_sim_epoch()

        if msg.get_type() in _GCS_TELEMETRY_TYPES:
            self._forward_to_gcs(msg)

        self.data_logger.write(
            {
                "type": "mavlink_in",
                "msg_type": msg.get_type(),
                "data": make_json_safe(msg.to_dict()),
                "time_received": time_received,
            }
        )

    def stop(self) -> None:
        """Signal the thread to stop, and write its buffered records to disk."""
        self._stop_event.set()
        self.join()
        self.conn.close()
        # The logger may outlive this manager (Logic's RID thread, a notebook
        # kernel), so flush rather than close: the file is complete right away.
        self.data_logger.flush()

    def _log_sim_epoch(self) -> None:
        """
        Log the launch epoch once, as soon as the state has set it.

        One `sim_epoch` record: the sim clock that `sim_elapsed_s` (and so every
        launch-relative time, e.g. `not_before_s`) counts from. Analysis reads it
        back with `log_reader.read_sim_epoch` instead of re-deriving it.
        """
        epoch = self.state.sim_epoch_s()
        if epoch is None:
            return
        self.data_logger.write({"type": "sim_epoch", "t": epoch})
        self._epoch_logged = True

    def report_sim_epoch(self) -> None:
        """
        Tell every GCS this vehicle's launch epoch (`DEBUG_VECT` `SIM_EPOCH`).

        A GCS's own first-heard epoch is late (it starts listening after the
        logic), so its `sim_elapsed_s` would lag the logic's by seconds and a
        shared start time would fire late on the GCS side. `time_usec` carries
        the epoch exactly; the logic loop repeats it (heartbeat rate) so a GCS
        that starts late still gets it. Not logged per send: the epoch is
        logged once as `sim_epoch`.
        """
        epoch = self.state.sim_epoch_s()
        if epoch is None or not self.gcs_conns:
            return
        msg = self.conn.mav.debug_vect_encode(
            SIM_EPOCH_NAME.encode(), round(epoch * 1e6), 0.0, 0.0, 0.0
        )
        self._forward_to_gcs(msg)

    def _forward_to_gcs(self, msg: mavlink.MAVLink_message) -> None:
        """Send `msg` on every GCS link, serialized with other GCS writers."""
        with self._gcs_lock:
            for gcs_conn in self.gcs_conns:
                try:
                    gcs_conn.mav.send(msg)
                except Exception as fwd_exc:
                    logging.debug("GCS telemetry forward error: %s", fwd_exc)

    def send_to_gcs(self, msg: mavlink.MAVLink_message) -> None:
        """
        Send a logic-generated message (not autopilot telemetry) to every GCS.

        No-op for an unmonitored vehicle. Logged as `mavlink_to_gcs` so the
        vehicle's JSONL shows what it reported.
        """
        if not self.gcs_conns:
            return
        self._forward_to_gcs(msg)
        self.data_logger.write(
            {
                "type": "mavlink_to_gcs",
                "msg_type": msg.get_type(),
                "data": make_json_safe(msg.to_dict()),
                "time_sent": time.time(),
            }
        )

    def report_rid_rx(self, reception: RIDReception) -> None:
        """Forward one Remote ID reception to all GCS telemetry links."""
        if reception.rssi_dbm is None or reception.doppler_hz is None:
            return
        beacon = reception.beacon
        msg = MAVLink_rid_reception_message(
            beacon_time_usec=round(beacon.last_update * 1e6),
            transmitter_sysid=beacon.sysid,
            rssi_dbm=reception.rssi_dbm,
            doppler_hz=reception.doppler_hz,
        )
        self.send_to_gcs(msg)

    def send(self, msg: mavlink.MAVLink_message) -> None:
        """Send a MAVLink message and log it."""
        try:
            self.conn.mav.send(msg)

            self.data_logger.write(
                {
                    "type": "mavlink_out",
                    "msg_type": msg.get_type(),
                    "data": make_json_safe(msg.to_dict()),
                    "time_sent": time.time(),
                }
            )

        except Exception as e:
            logging.error(f"MAVLink send error: {e}")
