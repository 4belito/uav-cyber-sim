"""Helpers for MAVLink message streams."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from typing import TYPE_CHECKING, TypeAlias, cast

import pymavlink.dialects.v20.ardupilotmega as mavlink
import pymavlink.dialects.v20.development as development_mavlink

from simulator.helpers.connections.mavlink.enums import CmdSet, DataStream, Frame

if TYPE_CHECKING:
    from simulator.helpers.connections.mavlink.customtypes.mavconn import MAVConnection
    from simulator.helpers.coordinates import ENU, LLA


class DummyWriter:
    """Output sink for a MAVLink codec that only decodes: discards all bytes."""

    def write(self, data: bytes) -> int:
        """Discard `data` and report it as fully written."""
        return len(data)


secondary_decoder = development_mavlink.MAVLink(DummyWriter())

JSONType: TypeAlias = (
    dict[str, "JSONType"] | list["JSONType"] | str | int | float | bool | None
)


# SET_POSITION_TARGET type masks (a set bit = ignore that field). Both ignore
# acceleration, yaw and yaw rate.
POSITION_TYPE_MASK = 0b110111111000
# Position + velocity: the velocity is a feed-forward, so the copter tracks a
# moving target without lagging behind it.
POSITION_VELOCITY_TYPE_MASK = 0b110111000000


def encode_position_target(
    mav: mavlink.MAVLink,
    target_system: int,
    target_component: int,
    target: LLA,
    velocity: ENU | None = None,
) -> mavlink.MAVLink_set_position_target_global_int_message:
    """
    Build SET_POSITION_TARGET_GLOBAL_INT for a global target (relative alt, m).

    Pass `velocity` (ENU, m/s) to add a velocity feed-forward; the type mask
    follows from it (position only, or position + velocity).
    """
    type_mask = POSITION_TYPE_MASK
    vel_ned: tuple[float, float, float] = (0.0, 0.0, 0.0)
    if velocity is not None:
        type_mask = POSITION_VELOCITY_TYPE_MASK
        ned = velocity.to_ned()
        vel_ned = (ned.x, ned.y, ned.z)
    return mav.set_position_target_global_int_encode(
        10,  # time_boot_ms
        target_system,
        target_component,
        Frame.GLOBAL_INT,
        type_mask,
        *target.to_global_int_alt_in_meters(),
        *vel_ned,
        0,  # afx
        0,  # afy
        0,  # afz
        0,  # yaw
        0,  # yaw_rate
    )


def ask_msg(
    conn: MAVConnection,
    msg_id: int,
    interval: int = 1_000_000,
) -> mavlink.MAVLink_command_long_message:
    """Request periodic sending of a MAVLink message (1 Hz)."""
    msg = conn.mav.command_long_encode(
        conn.target_system,
        conn.target_component,
        CmdSet.MESSAGE_INTERVAL,
        0,
        msg_id,
        interval,  # microseconds
        0,
        0,
        0,
        0,
        0,
    )
    return msg


def stop_msg(conn: MAVConnection, msg_id: int) -> mavlink.MAVLink_command_long_message:
    """Stop sending a specific MAVLink message (interval -1)."""
    return ask_msg(conn, msg_id, interval=-1)


def request_sensor_streams(
    conn: MAVConnection,
    stream_ids: list[DataStream],
    rate_hz: int = 5,
) -> dict[str, mavlink.MAVLink_request_data_stream_message]:
    """Request sensor messages from ArduPilot."""
    msgs: dict[str, mavlink.MAVLink_request_data_stream_message] = {}
    for stream_id in stream_ids:
        msgs[stream_id.name] = conn.mav.request_data_stream_encode(
            target_system=conn.target_system,
            target_component=conn.target_component,
            req_stream_id=stream_id,
            req_message_rate=rate_hz,
            start_stop=1,
        )
    return msgs


def decode_unknown_message(msg: mavlink.MAVLink_message) -> mavlink.MAVLink_message:
    """Attempt to decode an UNKNOWN_* message using a secondary MAVLink parser."""
    try:
        buf = msg.get_msgbuf()
        decoded = None
        for byte in buf:
            decoded = secondary_decoder.parse_char(bytes([byte]))
        if decoded is not None:
            return cast("mavlink.MAVLink_message", decoded)
    except Exception:
        pass
    return msg


def make_json_safe(obj: object) -> JSONType:
    """
    Recursively convert an object to a JSON-serializable structure, decoding bytes
    and converting unknown types to strings.
    """
    if isinstance(obj, (bytes, bytearray)):
        return obj.decode("utf-8", errors="ignore").strip("\x00")

    elif isinstance(obj, Mapping):
        obj_map = cast("Mapping[object, object]", obj)
        return {str(k): make_json_safe(v) for k, v in obj_map.items()}

    elif isinstance(obj, Sequence) and not isinstance(obj, (str, bytes, bytearray)):
        obj_seq = cast("Sequence[object]", obj)
        return [make_json_safe(v) for v in obj_seq]

    elif isinstance(obj, (str, int, float, bool)) or obj is None:
        return obj

    else:
        # fallback for unknown objects (e.g. enums, custom classes)
        return str(obj)
