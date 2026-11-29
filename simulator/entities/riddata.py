"""RIDData class definition."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, TypedDict

if TYPE_CHECKING:
    from simulator.helpers.coordinates import ENU, GRA


class RIDDict(TypedDict):
    """Serializable representation of RIDData for storage and transmission."""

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
    rssi_dbm: float | None


@dataclass
class RIDData:
    """
    Data class for Remote ID information.

    Every field but `rssi_dbm` is the broadcast message itself, i.e. what the
    sender *claims*. `rssi_dbm` is receiver-side metadata: the signal strength
    the receiving radio measured. Only the channel (the Oracle, when it has a
    `RadioModel`) sets it, from the sender's *true* position; it is `None` on the
    sender's side and whenever no radio model is simulated.
    """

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
    rssi_dbm: float | None = None  # set by the channel on reception

    def to_dict(self) -> RIDDict:
        """Convert RIDData into a serializable dictionary."""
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
            "rssi_dbm": self.rssi_dbm,
        }


@dataclass
class RIDFrame:
    """
    What a vehicle's `RIDManager` hands the Oracle: the broadcast plus physics.

    `rid` is the message as transmitted (possibly spoofed). `true_enu_pos` is
    where the transmitter physically is. The Oracle models the radio channel, so
    it needs the true position to compute what receivers measure (`rssi_dbm`).
    It is stripped before relaying: receivers only ever get `rid`.
    """

    rid: RIDData
    true_enu_pos: ENU
