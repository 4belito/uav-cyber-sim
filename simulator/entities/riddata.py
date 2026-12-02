"""RIDData class definition."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, TypedDict

if TYPE_CHECKING:
    from simulator.helpers.coordinates import ENU, GRA


class RIDBeaconDict(TypedDict):
    """Serializable representation of the spoofable RID beacon."""

    sysid: int
    gra_pos: dict[str, float]
    enu_pos: dict[str, float]
    enu_vel: dict[str, float]
    speed: float
    cog: float
    ele: float
    rel_alt: float
    hdg: float
    last_update: float


class RIDReceptionDict(TypedDict):
    """Serializable representation of a beacon and its receiver measurements."""

    beacon: RIDBeaconDict
    rssi_dbm: float | None
    doppler_hz: float | None


@dataclass
class RIDData:
    """Remote ID beacon fields as transmitted, including any spoofed claims."""

    sysid: int
    gra_pos: GRA  # global position
    enu_pos: ENU  # m/s relative to origin
    enu_vel: ENU  # m/s relative to uav
    speed: float  # m/s
    cog: float  # angle of course over ground,(0° = North, 90° = East)
    ele: float  # elevation angle,(0° = North, 90° = Up)
    rel_alt: float  # meters relative to takeoff
    hdg: float  # degrees - like cog but for uav heading
    last_update: float  # sender boot clock (s); also identifies the beacon

    def to_dict(self) -> RIDBeaconDict:
        """Serialize only the beacon fields that a sender claims."""
        return {
            "sysid": self.sysid,
            "gra_pos": self.gra_pos._asdict(),
            "enu_pos": self.enu_pos._asdict(),
            "enu_vel": self.enu_vel._asdict(),
            "speed": self.speed,
            "cog": self.cog,
            "ele": self.ele,
            "rel_alt": self.rel_alt,
            "hdg": self.hdg,
            "last_update": self.last_update,
        }


@dataclass
class RIDReception:
    """A received beacon plus measurements produced by the simulated radio."""

    beacon: RIDData
    rssi_dbm: float | None = None
    doppler_hz: float | None = None

    def to_dict(self) -> RIDReceptionDict:
        """Serialize the beacon separately from receiver-side measurements."""
        return {
            "beacon": self.beacon.to_dict(),
            "rssi_dbm": self.rssi_dbm,
            "doppler_hz": self.doppler_hz,
        }


@dataclass
class RIDFrame:
    """Sender-to-Oracle envelope separating a spoofable beacon from ground truth."""

    beacon: RIDData
    true_enu_pos: ENU
    true_enu_vel: ENU
