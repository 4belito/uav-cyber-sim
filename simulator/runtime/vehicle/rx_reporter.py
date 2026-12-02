"""
Observer-side Remote ID reception reports: received beacons -> GCS.

A vehicle with `SimVehicle.report_rid_rx` acts as a radio sensor for a
localizing GCS. Each `RIDReception` keeps the spoofable beacon separate from
the Oracle-computed RSSI and Doppler measurements. `report_rid_rx` forwards one
`DEBUG_VECT` per reception:

- `name` = `RID_RX`
- `time_usec` = the beacon's transmit time (sender boot clock, µs). Every
  observer hearing the same beacon reports the same value, so the GCS can
  group the measurements of one transmission.
- `x` = RSSI (dBm), `y` = transmitter sysid, `z` = Doppler shift (Hz).
"""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from simulator.entities.riddata import RIDReception
    from simulator.runtime.vehicle.mav_manager import MAVLinkManager

RID_RX_NAME = "RID_RX"


def report_rid_rx(reception: RIDReception, mav_manager: MAVLinkManager) -> None:
    """
    Report what this vehicle measured on one received beacon to its GCSs.

    Meant as `RIDManager`'s `on_reception` callback, so it runs on the receive
    thread as each reception arrives. Receptions without measurements (no radio
    model) are skipped. The Oracle never relays a vehicle's own beacons back to
    it.
    """
    if reception.rssi_dbm is None or reception.doppler_hz is None:
        return
    beacon = reception.beacon
    msg = mav_manager.conn.mav.debug_vect_encode(
        RID_RX_NAME.encode(),
        round(beacon.last_update * 1e6),
        reception.rssi_dbm,
        float(beacon.sysid),
        reception.doppler_hz,
    )
    mav_manager.send_to_gcs(msg)
