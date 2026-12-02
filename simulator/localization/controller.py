"""`LocalizationController`: a GCS's `RIDLocalizer`, fed from telemetry."""

from __future__ import annotations

import logging
from typing import TYPE_CHECKING, cast

from simulator.control.base import Controller
from simulator.helpers.coordinates import ENU, GRA
from simulator.localization.estimate import estimates_path
from simulator.localization.localizer import RIDLocalizer
from simulator.runtime.vehicle.rx_reporter import RID_RX_NAME

if TYPE_CHECKING:
    import pymavlink.dialects.v20.ardupilotmega as mavlink

    from simulator.control.base import GCSContext
    from simulator.localization.estimate import BeaconEstimator


class LocalizationController(Controller):
    """
    Localize Remote ID transmitters from every monitored vehicle's reports.

    Watches all of the GCS's vehicles: any of them may be an observer
    (`SimVehicle.report_rid_rx`). Each one's `GLOBAL_POSITION_INT` updates its
    observer state and each `DEBUG_VECT RID_RX` adds a reception; estimates go
    to `data/rid_estimates_<gcs>.jsonl`. Needs no ticks.
    """

    def __init__(self, estimator: BeaconEstimator, ctx: GCSContext) -> None:
        self.estimator = estimator
        self.gra_origin = ctx.gra_origin
        self.localizer = RIDLocalizer(estimator, log_path=estimates_path(ctx.name))
        self._watches = frozenset(ctx.sysids)
        logging.info(
            f"🛰️ GCS {ctx.name}: Remote ID localizer enabled "
            f"({type(estimator).__name__})"
        )

    @property
    def watches(self) -> frozenset[int]:
        """Return every monitored vehicle."""
        return self._watches

    def feed(self, sysid: int, msg: mavlink.MAVLink_message) -> None:
        """
        Route an observer's state and reception reports into the localizer.

        Dispatch on `get_type()`, not `isinstance`: connections decode with the
        dialect module `mavutil` loaded (v1.0 unless `MAVLINK20` is set), whose
        classes are distinct from the v2.0 ones imported here for typing, so an
        `isinstance` check would silently never match. `cast` only informs the
        type checker.
        """
        msg_type = msg.get_type()
        if msg_type == "GLOBAL_POSITION_INT":
            pos = cast("mavlink.MAVLink_global_position_int_message", msg)
            if not (pos.lat == 0 and pos.lon == 0):  # no EKF fix yet
                gra = GRA.from_global_int(pos.lat, pos.lon, pos.alt)
                vel = ENU.from_ned(pos.vx / 100, pos.vy / 100, pos.vz / 100)
                self.localizer.update_observer(sysid, self.gra_origin.to_rel(gra), vel)
        elif msg_type == "DEBUG_VECT":
            vect = cast("mavlink.MAVLink_debug_vect_message", msg)
            if vect.name == RID_RX_NAME:
                self.localizer.add_reception(
                    observer_sysid=sysid,
                    tx_sysid=round(vect.y),
                    beacon_usec=vect.time_usec,
                    rssi_dbm=vect.x,
                    doppler_hz=vect.z,
                )
