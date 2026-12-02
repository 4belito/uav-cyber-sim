"""Tests for the project-defined MAVLink Remote ID reception message."""

from __future__ import annotations

import io
import unittest
from pathlib import Path
from typing import Protocol, cast

from pymavlink import mavutil
from pymavlink.dialects.v20 import ardupilotmega as mavlink
from pymavlink.generator.mavparse import MAVXML, PROTOCOL_2_0

from simulator.helpers.connections.mavlink.customtypes.rid_reception import (
    RID_RECEPTION_ID,
    MAVLink_rid_reception_message,
)


class _MessageDefinition(Protocol):
    id: int
    name: str
    crc_extra: int
    fields: list[_MessageField]
    ordered_fieldnames: list[str]


class _MessageField(Protocol):
    name: str
    type: str


class _DialectDefinition(Protocol):
    message: list[_MessageDefinition]


class RIDReceptionMessageTests(unittest.TestCase):
    """Verify the message definition and MAVLink encoding/decoding."""

    def test_xml_crc_matches_registered_message(self) -> None:
        """Keep the Python wire codec aligned with the XML definition."""
        definition_path = (
            Path(__file__).parents[1]
            / "simulator/helpers/connections/mavlink/customtypes/rid_reception.xml"
        )
        definition = cast(
            "_DialectDefinition",
            MAVXML(str(definition_path), PROTOCOL_2_0),
        )
        message = definition.message[0]

        self.assertEqual(message.id, RID_RECEPTION_ID)
        self.assertEqual(message.name, "RID_RECEPTION")
        self.assertEqual(message.crc_extra, MAVLink_rid_reception_message.crc_extra)
        self.assertEqual(
            [field.name for field in message.fields],
            MAVLink_rid_reception_message.fieldnames,
        )
        self.assertEqual(
            [field.type for field in message.fields],
            MAVLink_rid_reception_message.fieldtypes,
        )
        self.assertEqual(
            message.ordered_fieldnames,
            MAVLink_rid_reception_message.ordered_fieldnames,
        )

    def test_message_round_trip_uses_mavlink_2_and_typed_fields(self) -> None:
        """Encode and decode a reception without overloading vector coordinates."""
        self.assertIs(mavutil.mavlink, mavlink)
        self.assertEqual(mavutil.mavlink.WIRE_PROTOCOL_VERSION, "2.0")
        self.assertIs(
            mavutil.mavlink.mavlink_map[RID_RECEPTION_ID],
            MAVLink_rid_reception_message,
        )

        wire = io.BytesIO()
        encoder = mavlink.MAVLink(wire, srcSystem=7, srcComponent=1)
        encoder.send(
            MAVLink_rid_reception_message(
                beacon_time_usec=123_456_789,
                transmitter_sysid=8,
                rssi_dbm=-61.5,
                doppler_hz=2.25,
            )
        )

        decoded_msg = mavlink.MAVLink(None).parse_char(wire.getvalue())
        self.assertIsNotNone(decoded_msg)
        decoded = cast("MAVLink_rid_reception_message", decoded_msg)
        self.assertEqual(decoded.get_type(), "RID_RECEPTION")
        self.assertEqual(decoded.get_srcSystem(), 7)
        self.assertEqual(decoded.beacon_time_usec, 123_456_789)
        self.assertEqual(decoded.transmitter_sysid, 8)
        self.assertEqual(decoded.rssi_dbm, -61.5)
        self.assertEqual(decoded.doppler_hz, 2.25)


if __name__ == "__main__":
    unittest.main()
