"""Utility functions for MAVLink connections and messaging."""

from __future__ import annotations

import logging
import os
import time
from typing import TYPE_CHECKING, Literal, cast

from pymavlink import mavutil

from simulator.helpers.connections.mavlink.customtypes.rid_reception import (
    RID_RECEPTION_ID,
    MAVLink_rid_reception_message,
)
from simulator.helpers.connections.mavlink.enums import Autopilot, Type

if TYPE_CHECKING:
    from simulator.helpers.connections.mavlink.customtypes.mavconn import MAVConnection

# The project-defined RID_RECEPTION message uses a MAVLink 2 message ID.
os.environ["MAVLINK20"] = "1"
mavutil.set_dialect("ardupilotmega")  # type: ignore[attr-defined]
if (
    mavutil.mavlink.mavlink_map.get(RID_RECEPTION_ID)
    is not MAVLink_rid_reception_message
):
    raise RuntimeError("RID_RECEPTION was not registered in the active MAVLink dialect")


def connect(
    device: str,
    src_sysid: int,
    src_compid: int,
    baud: int = 115200,
    retries: int = 3,
) -> MAVConnection:
    """
    Wrap `mavlink_connection` with a type cast to `MAVConnection`
    to enable clean static typing.
    Pass source_system and source_component to ensure correct sysid assignment.
    `retries` (pymavlink's default: 3) is how often a TCP connect is retried.
    """
    conn = mavutil.mavlink_connection(  # type: ignore[arg-type]
        device,
        source_system=src_sysid,
        source_component=src_compid,
        baud=baud,
        retries=retries,
    )
    return cast("MAVConnection", conn)


# taken from mavproxy
def send_heartbeat(
    conn: MAVConnection,
    sys_type: Type = Type.ONBOARD_CONTROLLER,
    autopilot: Autopilot = Autopilot.GENERIC,
    base_mode: int = 0,
    custom_mode: int = 0,
    system_status: int = 0,
) -> None:
    """Send a GCS heartbeat message to the UAV."""
    conn.mav.heartbeat_send(sys_type, autopilot, base_mode, custom_mode, system_status)


def create_udp_conn(
    base_port: int,
    offset: int,
    mode: Literal["receiver", "sender"],
    src_sysid: int,
    src_compid: int,
    wait_hb: bool = True,
) -> MAVConnection:
    """
    Create a MAVLink-over-UDP connection.

    Pass wait_hb=False for receiver sockets where no initial heartbeat is
    expected (e.g. command-channel listeners that only receive on demand).
    """
    port = base_port + offset
    if mode == "receiver":
        conn = connect(f"udp:127.0.0.1:{port}", src_sysid, src_compid)
        if wait_hb:
            conn.wait_heartbeat()
    else:  # mode == "sender"
        conn = connect(f"udpout:127.0.0.1:{port}", src_sysid, src_compid)  # send-only
    return conn


def create_tcp_conn(
    base_port: int,
    offset: int,
    src_sysid: int,
    src_compid: int,
    role: Literal["client", "server"],
    sys_type: Type = Type.ONBOARD_CONTROLLER,
    ardupilot: Autopilot = Autopilot.GENERIC,
    retry_window: float = 15.0,
    wait_hb: bool = True,
) -> MAVConnection:
    """
    Create an in or out connection and wait for the peer's heartbeat.

    Pass wait_hb=False when the peer cannot answer yet: a clock-gated SITL
    (seeded runs) sends nothing until the clock starts.
    """
    port = base_port + offset
    device_str = f"tcp{'in' if role == 'server' else ''}:127.0.0.1:{port}"
    is_client = role == "client"

    attempt = 0
    start_time = time.time()
    while True:
        attempt += 1
        try:
            conn = connect(device_str, src_sysid, src_compid)
            conn.mav.heartbeat_send(sys_type, ardupilot, 0, 0, 0)
            if wait_hb:
                conn.wait_heartbeat()
            return conn
        except Exception as e:
            if not is_client:
                logging.error(f"Failed to create TCP connection on port {port}: {e}")
                raise

            elapsed = time.time() - start_time
            remaining = retry_window - elapsed
            if remaining <= 0:
                logging.error(
                    f"Failed to create TCP connection on port {port} after "
                    f"{attempt} attempts: {e}"
                )
                raise e

            backoff = min(0.1 * attempt, 0.5, remaining)
            logging.warning(
                f"TCP client connection to port {port} failed (attempt {attempt}): {e}."
                f" Retrying in {backoff}"
            )
            time.sleep(backoff)
