"""`VehicleCommander`: a GCS-side command link to one owned vehicle."""

from __future__ import annotations

from typing import TYPE_CHECKING

from simulator.config import DATA_PATH
from simulator.helpers.logging.data_logger import DataLogger
from simulator.runtime.vehicle.mav_manager import MAVLinkManager

if TYPE_CHECKING:
    import pymavlink.dialects.v20.ardupilotmega as mavlink

    from simulator.helpers.connections import MAVConnection
    from simulator.helpers.coordinates import GRA
    from simulator.planner.step import MissionElement
    from simulator.runtime.vehicle.state import VehicleStateP


class VehicleCommander:
    """
    Command one vehicle over a command link, with the planner's machinery.

    Targets `cmd_conn` at the vehicle's flight controller, wraps it in a
    `MAVLinkManager` (commands logged to `data_logger`, by default
    `data/gcs_cmd`), keeps its telemetry state from `feed`, and binds plans,
    actions or steps to it (`bind`) so they can `act` on the vehicle. Shared by
    every controller that commands vehicles (`InterventionRunner`,
    `ObserverGameController`).
    """

    def __init__(
        self,
        sysid: int,
        cmd_conn: MAVConnection,
        gra_origin: GRA,
        data_logger: DataLogger | None = None,
    ) -> None:
        self.sysid = sysid
        self.gra_origin = gra_origin
        cmd_conn.target_system = sysid
        cmd_conn.target_component = 1
        self.mav = MAVLinkManager(
            conn=cmd_conn,
            data_logger=data_logger
            or DataLogger(path=DATA_PATH / "gcs_cmd", sysid=sysid),
        )

    @property
    def conn(self) -> MAVConnection:
        """Return the command link."""
        return self.mav.conn

    @property
    def state(self) -> VehicleStateP:
        """Return the vehicle state built from the fed telemetry."""
        return self.mav.state

    def feed(self, msg: mavlink.MAVLink_message) -> None:
        """Cache one telemetry message from the vehicle."""
        self.mav.state.update(msg)

    def bind(self, element: MissionElement) -> None:
        """Bind a plan / action / step to this vehicle."""
        element.bind(self.gra_origin, self.mav)

    def send(self, msg: mavlink.MAVLink_message) -> None:
        """Send one command message."""
        self.mav.send(msg)
