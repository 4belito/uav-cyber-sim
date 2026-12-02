"""MAVLink extension message for measured Remote ID receptions."""

from __future__ import annotations

import struct
from typing import TYPE_CHECKING

from pymavlink.dialects.v20 import ardupilotmega as mavlink

if TYPE_CHECKING:
    from pymavlink.dialects.v20.ardupilotmega import MAVLink

RID_RECEPTION_ID = 42010


class MAVLink_rid_reception_message(mavlink.MAVLink_message):
    """A beacon reception and the observer's radio measurements."""

    id = RID_RECEPTION_ID
    msgname = "RID_RECEPTION"
    fieldnames = [
        "beacon_time_usec",
        "transmitter_sysid",
        "rssi_dbm",
        "doppler_hz",
    ]
    ordered_fieldnames = [
        "beacon_time_usec",
        "rssi_dbm",
        "doppler_hz",
        "transmitter_sysid",
    ]
    fieldtypes = ["uint64_t", "uint8_t", "float", "float"]
    fielddisplays_by_name: dict[str, str] = {}
    fieldenums_by_name: dict[str, str] = {}
    fieldunits_by_name = {
        "beacon_time_usec": "us",
        "rssi_dbm": "dBm",
        "doppler_hz": "Hz",
    }
    native_format = bytearray(b"<QffB")
    orders = [0, 3, 1, 2]
    lengths = [1, 1, 1, 1]
    array_lengths = [0, 0, 0, 0]
    crc_extra = 166
    unpacker = struct.Struct("<QffB")

    def __init__(
        self,
        beacon_time_usec: int,
        transmitter_sysid: int,
        rssi_dbm: float,
        doppler_hz: float,
    ) -> None:
        super().__init__(self.id, self.msgname)
        self._fieldnames = self.fieldnames
        self.beacon_time_usec = beacon_time_usec
        self.transmitter_sysid = transmitter_sysid
        self.rssi_dbm = rssi_dbm
        self.doppler_hz = doppler_hz

    def pack(self, mav: MAVLink, force_mavlink1: bool = False) -> bytes:
        """Serialize fields in MAVLink wire order."""
        payload = self.unpacker.pack(
            self.beacon_time_usec,
            self.rssi_dbm,
            self.doppler_hz,
            self.transmitter_sysid,
        )
        return self._pack(
            mav,
            self.crc_extra,
            payload,
            force_mavlink1=force_mavlink1,
        )


if RID_RECEPTION_ID in mavlink.mavlink_map:
    raise RuntimeError(f"MAVLink message ID {RID_RECEPTION_ID} is already in use")

mavlink.mavlink_map[RID_RECEPTION_ID] = MAVLink_rid_reception_message
