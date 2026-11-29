"""
Observer-side Remote ID RSSI reporting: received beacons -> GCS.

A vehicle with `SimVehicle.report_rid_rssi` acts as an RSSI sensor for a
localizing GCS. Each beacon it hears carries the RSSI its radio measured (set by
the Oracle's channel model). `report_rid_rssi` forwards one `DEBUG_VECT` per beacon:

- `name` = `RID_RSSI`
- `time_usec` = the beacon's transmit time (sender boot clock, µs). Every
  observer hearing the same beacon reports the same value, so the GCS can
  group the measurements of one transmission.
- `x` = RSSI (dBm), `y` = transmitter sysid, `z` = unused (0).
"""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from simulator.entities.riddata import RIDData
    from simulator.runtime.vehicle.mav_manager import MAVLinkManager

RID_RSSI_NAME = "RID_RSSI"


def report_rid_rssi(rid: RIDData, mav_manager: MAVLinkManager) -> None:
    """
    Report one received beacon's RSSI to the vehicle's GCSs.

    Meant as `RIDManager`'s `on_beacon` callback, so it runs on the receive
    thread as each beacon arrives. Beacons without RSSI (no radio model) are
    skipped. The Oracle never relays a vehicle's own beacons back to it.
    """
    if rid.rssi_dbm is None:
        return
    msg = mav_manager.conn.mav.debug_vect_encode(
        RID_RSSI_NAME.encode(),
        round(rid.last_update * 1e6),
        rid.rssi_dbm,
        float(rid.sysid),
        0.0,
    )
    mav_manager.send_to_gcs(msg)
