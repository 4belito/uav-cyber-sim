"""
How a GCS localizes Remote ID transmitters: one controller spec per method.

Added to a GCS with `SimGCS.add` (at most one per GCS). Each class carries only
the options its method uses, so a combination such as RSSI with UKF settings
can't be expressed:

- `RSSILocalization` — RSSI ranging + multilateration (`RSSIMultilateration`).
- `DopplerLocalization` — a per-transmitter Doppler UKF (`DopplerUKF`).

Both carry `radio`: the GCS's *belief* about the channel, which may differ from
the Oracle's `radio` (the physics). In the GCS process each becomes a
`LocalizationController` (`simulator.localization.controller`), which other
controllers (e.g. `ObserverGame`) can read estimates from.

To add a method: an estimator module, and a `LocalizationSpec` subclass here
with a `KIND`, `make_estimator`, `to_dict` and `from_dict`.
"""

from __future__ import annotations

import math
from abc import abstractmethod
from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any, ClassVar, Self

from simulator.control.spec import ControllerSpec
from simulator.entities.radio import RadioModel
from simulator.localization.doppler import DopplerUKF, UKFSettings
from simulator.localization.rssi import MIN_OBSERVERS, RSSIMultilateration

if TYPE_CHECKING:
    from collections.abc import Mapping

    from simulator.control.base import GCSContext
    from simulator.entities.simgcs import SimGCS
    from simulator.localization.controller import LocalizationController
    from simulator.localization.estimate import BeaconEstimator


class LocalizationSpec(ControllerSpec):
    """Base of the localization specs: a `radio` belief and an estimator."""

    radio: RadioModel

    @abstractmethod
    def make_estimator(self) -> BeaconEstimator:
        """Build the estimator this method uses."""

    def check(self, gcs: SimGCS) -> None:
        """One localizer per GCS: they would share its estimates log."""
        n = sum(isinstance(s, LocalizationSpec) for s in gcs.controllers)
        if n > 1:
            raise ValueError(f"GCS {gcs.name!r} has {n} localizations; at most 1")

    def make(self, ctx: GCSContext) -> LocalizationController:
        """Build the localizer over every vehicle the GCS monitors."""
        from simulator.localization.controller import LocalizationController

        return LocalizationController(self.make_estimator(), ctx)


@dataclass(frozen=True)
class RSSILocalization(LocalizationSpec):
    """
    Localize by RSSI ranging + multilateration.

    - `radio` — the channel model used to convert RSSI to range.
    - `min_observers` — observers that must hear the same beacon before it is
      solved (>= 4, the minimum for 3-D multilateration).
    - `range_std_m` — additional 1-σ range error (e.g. from stale observer
      telemetry); RSSI noise from `radio` is included separately.
    """

    KIND: ClassVar[str] = "rssi_localization"

    radio: RadioModel
    min_observers: int = MIN_OBSERVERS
    range_std_m: float = 0.0

    def __post_init__(self) -> None:
        """Fail at configuration time rather than in the GCS process."""
        if self.min_observers < MIN_OBSERVERS:
            raise ValueError(f"min_observers must be >= {MIN_OBSERVERS}")
        if not math.isfinite(self.range_std_m) or self.range_std_m < 0:
            raise ValueError("range_std_m must be finite and non-negative")

    def make_estimator(self) -> RSSIMultilateration:
        """Build the (stateless) estimator."""
        return RSSIMultilateration(self.radio, self.min_observers, self.range_std_m)

    def to_dict(self) -> dict[str, Any]:
        """Serialize for the GCS config JSON."""
        return {
            "kind": self.KIND,
            "radio": self.radio.to_dict(),
            "min_observers": self.min_observers,
            "range_std_m": self.range_std_m,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> Self:
        """Rebuild from `to_dict` output."""
        return cls(
            RadioModel.from_dict(data["radio"]),
            int(data["min_observers"]),
            float(data.get("range_std_m", 0.0)),
        )


@dataclass(frozen=True)
class DopplerLocalization(LocalizationSpec):
    """
    Localize with a per-transmitter Doppler UKF.

    - `radio` — the channel model (its carrier frequency sets the wavelength).
    - `ukf` — the filter's settings.
    - `start_on_demand` — ignore beacons until a consumer calls
      `DopplerUKF.start()`. Otherwise the UKF tracks from the first beacon. An
      `ObserverGame` calls `start()` at the game start either way, which resets
      the tracks: with `False` the estimates before the game are shown (they are
      inaccurate while the copters hover) but do not affect the game's.
    """

    KIND: ClassVar[str] = "doppler_localization"

    radio: RadioModel
    ukf: UKFSettings = field(default_factory=UKFSettings)
    start_on_demand: bool = False

    def make_estimator(self) -> DopplerUKF:
        """Build the UKF (idle until `start()` when `start_on_demand`)."""
        return DopplerUKF(self.radio, self.ukf, active=not self.start_on_demand)

    def to_dict(self) -> dict[str, Any]:
        """Serialize for the GCS config JSON."""
        return {
            "kind": self.KIND,
            "radio": self.radio.to_dict(),
            "ukf": self.ukf.to_dict(),
            "start_on_demand": self.start_on_demand,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> Self:
        """Rebuild from `to_dict` output."""
        return cls(
            RadioModel.from_dict(data["radio"]),
            UKFSettings.from_dict(data["ukf"]),
            bool(data["start_on_demand"]),
        )
