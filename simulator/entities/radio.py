"""
`RadioModel`: the Remote ID physical layer (log-distance path loss).

Ported from `rid_localization` (`propagation/log_distance.py` and
`localization/rssi_range.py`) so the simulator does not depend on that package.

The received power at distance `d` is

    Pr(d) = Pr(d0) - 10 n log10(d / d0)

where `Pr(d0)` is the transmit power plus antenna gains minus the free-space path
loss at the reference distance `d0`. It has two roles:

- **Physics** (`Oracle(radio=...)`): one model for every link in the world.
  `rssi_dbm` *generates* each beacon's RSSI from the true transmitter-receiver
  distance.
- **Belief** (`SimGCS(localize_rid=...)`): what a localizing GCS *assumes* the
  channel is. `range_m` *inverts* a reported RSSI into a range estimate.

Passing the same object to both models a GCS that knows the channel exactly;
different objects model a GCS whose assumptions are off.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, TypedDict

if TYPE_CHECKING:
    import numpy as np

SPEED_OF_LIGHT_MPS = 299_792_458.0


class RadioModelDict(TypedDict):
    """JSON form of `RadioModel`, for the process config files."""

    tx_power_dbm: float
    carrier_frequency_hz: float
    path_loss_exponent: float
    reference_distance_m: float
    tx_gain_dbi: float
    rx_gain_dbi: float
    noise_std_db: float


@dataclass(frozen=True)
class RadioModel:
    """
    Log-distance path-loss model for Remote ID beacons.

    Fields (defaults: an ideal, noise-free 2.4 GHz Wi-Fi link in free space):

    - `tx_power_dbm` — transmitter power.
    - `carrier_frequency_hz` — carrier; sets the free-space loss at `d0`.
    - `path_loss_exponent` — `n`; 2 is free space, larger means harsher.
    - `reference_distance_m` — `d0`; distances below it are clamped to it.
    - `tx_gain_dbi` / `rx_gain_dbi` — antenna gains.
    - `noise_std_db` — std-dev of zero-mean Gaussian RSSI noise; 0 is ideal.
    """

    tx_power_dbm: float = 20.0
    carrier_frequency_hz: float = 2.437e9
    path_loss_exponent: float = 2.0
    reference_distance_m: float = 1.0
    tx_gain_dbi: float = 0.0
    rx_gain_dbi: float = 0.0
    noise_std_db: float = 0.0

    def __post_init__(self) -> None:
        """Reject physically meaningless parameters."""
        if self.path_loss_exponent <= 0:
            raise ValueError("path_loss_exponent must be positive")
        if self.reference_distance_m <= 0:
            raise ValueError("reference_distance_m must be positive")
        if self.carrier_frequency_hz <= 0:
            raise ValueError("carrier_frequency_hz must be positive")
        if self.noise_std_db < 0:
            raise ValueError("noise_std_db cannot be negative")

    def reference_power_dbm(self) -> float:
        """Received power at the reference distance `d0` (free-space loss)."""
        wavelength_m = SPEED_OF_LIGHT_MPS / self.carrier_frequency_hz
        fspl_db = 20.0 * math.log10(
            4.0 * math.pi * self.reference_distance_m / wavelength_m
        )
        return self.tx_power_dbm + self.tx_gain_dbi + self.rx_gain_dbi - fspl_db

    def rssi_dbm(
        self, distance_m: float, rng: np.random.Generator | None = None
    ) -> float:
        """
        RSSI received at `distance_m` from the transmitter.

        Noise is added only when `noise_std_db > 0` and an `rng` is given, so
        the ideal model stays deterministic.
        """
        d = max(distance_m, self.reference_distance_m)
        rssi = self.reference_power_dbm() - 10.0 * self.path_loss_exponent * (
            math.log10(d / self.reference_distance_m)
        )
        if self.noise_std_db > 0 and rng is not None:
            rssi += float(rng.normal(0.0, self.noise_std_db))
        return rssi

    def range_m(self, rssi_dbm: float) -> float:
        """Invert the model: the transmitter range that would give `rssi_dbm`."""
        if not math.isfinite(rssi_dbm):
            return math.nan
        exponent = (self.reference_power_dbm() - rssi_dbm) / (
            10.0 * self.path_loss_exponent
        )
        return self.reference_distance_m * 10.0**exponent

    def to_dict(self) -> RadioModelDict:
        """Serialize for the GCS config JSON."""
        return {
            "tx_power_dbm": self.tx_power_dbm,
            "carrier_frequency_hz": self.carrier_frequency_hz,
            "path_loss_exponent": self.path_loss_exponent,
            "reference_distance_m": self.reference_distance_m,
            "tx_gain_dbi": self.tx_gain_dbi,
            "rx_gain_dbi": self.rx_gain_dbi,
            "noise_std_db": self.noise_std_db,
        }

    @classmethod
    def from_dict(cls, data: RadioModelDict) -> RadioModel:
        """Rebuild from `to_dict` output."""
        return cls(**data)
