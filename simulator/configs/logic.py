"""TypedDict schemas for logic runtime configuration."""

from __future__ import annotations

from typing import TYPE_CHECKING, Any, NotRequired, TypedDict

if TYPE_CHECKING:
    from simulator.clock.participants import ClockConfig


class LogicConfig(TypedDict):
    """
    UAV logic-process configuration.

    Notable optional fields:

    - `gcs_telem_ports` — UDP ports of every GCS monitoring this vehicle. Empty
      when the vehicle is unmonitored, in which case no telemetry is emitted and
      no GCS ack is awaited.
    - `rid_frequency` — Remote ID broadcast rate in Hz, set on the Oracle.
    - `spoof` — a serialized `SpoofProfile` for a spoofing vehicle; absent/None
      for an honest one (see `simulator.entities.spoof_profile`).
    - `report_rid_rx` — forward the RSSI and Doppler shift of every received
      Remote ID beacon to the GCSs as `RID_RECEPTION` (see
      `SimVehicle.report_rid_rx`).
    - `clock` — seeded runs only: the conductor and this Logic's participant
      id. Absent in a free-running run.
    - `owned_by_gcs` — seeded runs only: whether an owning GCS retires this
      vehicle's processes from the clock at the end of the mission; if not,
      the Logic retires them itself.
    """

    sysid: int
    veh_port_offset: int
    oracle_port_offset: int
    gra_origin_dict: dict[str, float]
    plan_spec: dict[str, Any]
    home_heading: NotRequired[float]
    mitm: NotRequired[bool]
    gcs_telem_ports: NotRequired[list[int]]
    rid_frequency: NotRequired[int]
    spoof: NotRequired[dict[str, Any] | None]
    report_rid_rx: NotRequired[bool]
    clock: NotRequired[ClockConfig]
    owned_by_gcs: NotRequired[bool]
