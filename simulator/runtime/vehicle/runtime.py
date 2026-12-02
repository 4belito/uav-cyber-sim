"""Composition root for one vehicle's communication runtime."""

from __future__ import annotations

import logging
from typing import TYPE_CHECKING, Protocol

from simulator.config import DATA_PATH
from simulator.helpers.connections import send_heartbeat
from simulator.helpers.logging.data_logger import DataLogger
from simulator.runtime.vehicle.gcs_cmd_forwarder import GCSCommandForwarder
from simulator.runtime.vehicle.mav_manager import MAVLinkManager
from simulator.runtime.vehicle.rid_manager import RIDManager

if TYPE_CHECKING:
    from collections.abc import Callable, Sequence

    from simulator.entities.spoof_profile import SpoofProfile
    from simulator.helpers.connections import MAVConnection
    from simulator.helpers.coordinates import GRA


class PeriodicEvent(Protocol):
    """Minimal interface for pymavlink periodic event triggers."""

    def trigger(self) -> bool:
        """Return whether this periodic event is due."""
        ...


class VehicleRuntime:
    """Own and coordinate the communication components for one vehicle."""

    def __init__(
        self,
        sysid: int,
        vehicle_port_offset: int,
        oracle_port_offset: int,
        gra_origin: GRA,
        autopilot_conn: MAVConnection,
        gcs_telemetry_conns: Sequence[MAVConnection],
        gcs_command_conn: MAVConnection,
        spoof: SpoofProfile | None = None,
        report_rid_rx_enabled: bool = False,
    ) -> None:
        self.sysid = sysid
        self.autopilot_conn = autopilot_conn
        self.gcs_telemetry_conns = list(gcs_telemetry_conns)
        self.gcs_command_conn = gcs_command_conn

        self.data_logger = DataLogger(path=DATA_PATH / "msgs", sysid=sysid)
        self.mavlink = MAVLinkManager(
            conn=autopilot_conn,
            data_logger=self.data_logger,
            gcs_conns=self.gcs_telemetry_conns,
        )
        self.remote_id = RIDManager(
            sysid,
            vehicle_port_offset,
            oracle_port_offset,
            gra_origin,
            data_logger=self.data_logger,
            spoof=spoof,
            on_reception=(
                self.mavlink.report_rid_rx
                if report_rid_rx_enabled
                else None
            ),
        )
        self.gcs_commands = GCSCommandForwarder(
            src_conn=gcs_command_conn,
            dst_conn=autopilot_conn,
        )

        self._mavlink_started = False
        self._gcs_commands_started = False

    def start(self) -> None:
        """Start all background communication workers."""
        self.mavlink.start()
        self._mavlink_started = True
        self.gcs_commands.start()
        self._gcs_commands_started = True
        self.remote_id.start()

    def flush(self) -> None:
        """Flush buffered runtime records."""
        self.data_logger.flush()

    def _close_safely(self, description: str, action: Callable[[], object]) -> None:
        """Attempt one cleanup action without blocking later cleanup."""
        try:
            action()
        except Exception as exc:
            logging.error("Vehicle %s %s failed: %s", self.sysid, description, exc)

    def tick(
        self,
        heartbeat_event: PeriodicEvent,
        rid_event: PeriodicEvent,
    ) -> None:
        """Handle heartbeat and Remote ID work for one logic-loop cycle."""
        if heartbeat_event.trigger():
            send_heartbeat(self.autopilot_conn)
            for conn in self.gcs_telemetry_conns:
                send_heartbeat(conn)
            self.mavlink.report_sim_epoch()

        if rid_event.trigger():
            pos = self.mavlink.state.get("GLOBAL_POSITION_INT")
            if pos:
                self.remote_id.update(pos.to_dict())
            if self.remote_id.pending:
                try:
                    self.remote_id.publish()
                except Exception as exc:
                    logging.error("Error sending RID data: %s", exc)

    def close(self, report_done: bool) -> None:
        """Stop workers and close every connection owned by this runtime."""
        self._close_safely("data logger flush", self.data_logger.flush)

        if self._mavlink_started:
            self._close_safely("MAVLink manager stop", self.mavlink.stop)
        else:
            self._close_safely(
                "autopilot connection close",
                self.autopilot_conn.close,
            )

        self._close_safely(
            "Remote ID manager stop",
            lambda: self.remote_id.stop(report_done=report_done),
        )

        if self._gcs_commands_started:
            self._close_safely(
                "GCS command forwarder stop",
                self.gcs_commands.stop,
            )
        else:
            self._close_safely(
                "GCS command connection close",
                self.gcs_command_conn.close,
            )

        for conn in self.gcs_telemetry_conns:
            self._close_safely(
                "GCS telemetry connection close",
                conn.close,
            )

        self._close_safely("data logger close", self.data_logger.close)
