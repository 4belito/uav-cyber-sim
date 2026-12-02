"""
What every localization method shares: receptions in, `RIDEstimate`s out.

- `Reception` — one observer's reception of one beacon.
- `BeaconEstimator` — the protocol each method implements (`RSSIMultilateration`,
  `DopplerUKF`): one beacon's receptions -> one transmitter estimate.
- `RIDEstimate` — an estimate, with its JSONL round trip (`read_rid_estimates`).
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from typing import TYPE_CHECKING, NotRequired, Protocol, TypedDict

from simulator.config import DATA_PATH
from simulator.helpers.coordinates import ENU

if TYPE_CHECKING:
    from collections.abc import Sequence
    from pathlib import Path

PositionCovariance = tuple[
    tuple[float, float, float],
    tuple[float, float, float],
    tuple[float, float, float],
]


class RIDEstimateDict(TypedDict):
    """JSON form of `RIDEstimate` (one line of `rid_estimates_<gcs>.jsonl`)."""

    t: float
    tx_sysid: int
    enu: list[float]
    std_m: float | None
    position_covariance_m2: NotRequired[list[list[float]] | None]


@dataclass(frozen=True)
class RIDEstimate:
    """
    Estimated position of a Remote ID transmitter at one beacon.

    - `t` — beacon transmit time, on the transmitter's sim clock (s); the same
      clock as its `GLOBAL_POSITION_INT.time_boot_ms`, so it lines up with the
      transmitter's true track.
    - `tx_sysid` — the sysid the beacon claims (a spoofer may lie about where
      it is, but the estimate is where its signal came from).
    - `enu` — estimated position (ENU, m).
    - `std_m` — scalar position uncertainty `sqrt(trace(P_pos))` (m) when the
      estimator provides a covariance; `None` otherwise.
    - `position_covariance_m2` — the 3-D position covariance (m²), when the
      estimator provides one.
    """

    t: float
    tx_sysid: int
    enu: ENU
    std_m: float | None = None
    position_covariance_m2: PositionCovariance | None = None

    def to_dict(self) -> RIDEstimateDict:
        """Serialize as one JSONL record."""
        return {
            "t": self.t,
            "tx_sysid": self.tx_sysid,
            "enu": list(self.enu),
            "std_m": self.std_m,
            "position_covariance_m2": (
                [list(row) for row in self.position_covariance_m2]
                if self.position_covariance_m2 is not None
                else None
            ),
        }

    @classmethod
    def from_dict(cls, d: RIDEstimateDict) -> RIDEstimate:
        """Rebuild from `to_dict` output."""
        covariance = d.get("position_covariance_m2")
        return cls(
            t=d["t"],
            tx_sysid=d["tx_sysid"],
            enu=ENU(*d["enu"]),
            std_m=d["std_m"],
            position_covariance_m2=(
                as_position_covariance(covariance) if covariance is not None else None
            ),
        )


def as_position_covariance(
    rows: Sequence[Sequence[float]],
) -> PositionCovariance:
    """Validate and convert a 3×3 position covariance to immutable tuples."""
    if len(rows) != 3 or any(len(row) != 3 for row in rows):
        raise ValueError("Position covariance must be a 3x3 matrix")
    values = tuple(tuple(float(value) for value in row) for row in rows)
    if not all(math.isfinite(value) for row in values for value in row):
        raise ValueError("Position covariance must contain only finite values")
    return (
        (values[0][0], values[0][1], values[0][2]),
        (values[1][0], values[1][1], values[1][2]),
        (values[2][0], values[2][1], values[2][2]),
    )


@dataclass(frozen=True)
class Reception:
    """
    One observer's reception of one beacon: where it was and what it measured.

    `pos`/`vel` are the observer's latest telemetry (ENU); `rssi_dbm` and
    `doppler_hz` are what its radio measured on the beacon.
    """

    pos: ENU
    vel: ENU
    rssi_dbm: float
    doppler_hz: float


class BeaconEstimator(Protocol):
    """Turn one beacon's receptions into a transmitter estimate."""

    @property
    def min_observers(self) -> int:
        """Return the receptions of one beacon needed before `estimate` is called."""
        ...

    def estimate(
        self, tx_sysid: int, t: float, receptions: Sequence[Reception]
    ) -> RIDEstimate | None:
        """Return the estimate for the beacon sent at `t`, or `None` if unsolvable."""
        ...


def read_rid_estimates(log_path: Path) -> list[RIDEstimate]:
    """Read back the estimates a `RIDLocalizer` logged; empty if no log exists."""
    if not log_path.exists():
        return []
    with log_path.open() as f:
        return [RIDEstimate.from_dict(json.loads(line)) for line in f]


def estimates_path(gcs_name: str) -> Path:
    """Return the JSONL file the localizer of GCS `gcs_name` writes."""
    return DATA_PATH / f"rid_estimates_{gcs_name}.jsonl"
