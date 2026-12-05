"""
RSSI localization: RSSI --range_m--> range --multilaterate--> position.

Ported from `rid_localization` (`localization/multilateration.py`,
`RangeMultilateration`); needs at least four observers.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from simulator.helpers.coordinates import ENU
from simulator.localization.estimate import (
    PositionCovariance,
    RIDEstimate,
    as_position_covariance,
)

if TYPE_CHECKING:
    from collections.abc import Sequence

    from numpy.typing import NDArray

    from simulator.entities.radio import RadioModel
    from simulator.localization.estimate import Reception

MIN_OBSERVERS = 4  # unconstrained linearized 3-D multilateration needs >= 4


def _valid_observations(
    positions: Sequence[ENU], ranges_m: Sequence[float]
) -> tuple[NDArray[np.float64], NDArray[np.float64]] | None:
    """
    Observer positions `(n, 3)` and ranges `(n,)`, keeping only finite positions
    with finite, positive ranges; `None` if fewer than `MIN_OBSERVERS` remain.
    """
    p: NDArray[np.float64] = np.asarray(positions, dtype=np.float64).reshape(-1, 3)
    r: NDArray[np.float64] = np.asarray(ranges_m, dtype=np.float64)
    valid = np.all(np.isfinite(p), axis=1) & np.isfinite(r) & (r > 0.0)
    p, r = p[valid], r[valid]
    if len(p) < MIN_OBSERVERS:
        return None
    return p, r


def multilaterate(positions: Sequence[ENU], ranges_m: Sequence[float]) -> ENU | None:
    """
    Solve `||x - p_i|| = r_i` for `x` by linearized least squares.

    Subtracting the first observer's equation from the others eliminates
    `||x||^2`, leaving `2 (p_i - p_0)^T x = ||p_i||^2 - ||p_0||^2 + r_0^2 - r_i^2`.
    Non-finite or non-positive ranges are dropped first. Returns `None` when
    fewer than four observers remain or the geometry is degenerate (rank < 3).
    """
    obs = _valid_observations(positions, ranges_m)
    if obs is None:
        return None
    p, r = obs
    a: NDArray[np.float64] = 2.0 * (p[1:] - p[0])
    b: NDArray[np.float64] = (
        np.sum(p[1:] ** 2, axis=1) - float(p[0] @ p[0]) + r[0] ** 2 - r[1:] ** 2
    )
    if np.linalg.matrix_rank(a) < 3:
        return None
    x = np.linalg.lstsq(a, b, rcond=None)[0]
    return ENU(*x.tolist())


def _range_position_covariance(
    target: ENU,
    positions: Sequence[ENU],
    ranges_m: Sequence[float],
    radio: RadioModel,
    range_std_m: float,
) -> PositionCovariance | None:
    """Approximate position covariance from range noise and local geometry."""
    obs = _valid_observations(positions, ranges_m)
    if obs is None:
        return None
    p, r = obs

    delta: NDArray[np.float64] = np.asarray(list(target), dtype=np.float64) - p
    distances: NDArray[np.float64] = np.linalg.norm(delta, axis=1)
    if np.any(distances < 1e-6):
        return None
    h: NDArray[np.float64] = delta / distances[:, None]
    if np.linalg.matrix_rank(h) < 3:
        return None

    rssi_range_std = (
        math.log(10.0) * r * radio.noise_std_db / (10.0 * radio.path_loss_exponent)
    )
    range_stds = np.hypot(range_std_m, rssi_range_std)
    if np.all(range_stds == 0.0):
        covariance = np.zeros((3, 3), dtype=np.float64)
    elif np.any(range_stds == 0.0):
        return None
    else:
        information = h.T @ (h / range_stds[:, None] ** 2)
        try:
            covariance = np.asarray(np.linalg.inv(information), dtype=np.float64)
        except np.linalg.LinAlgError:
            return None
    if not np.all(np.isfinite(covariance)):
        return None
    return as_position_covariance(covariance.tolist())


@dataclass(frozen=True)
class RSSIMultilateration:
    """`BeaconEstimator` by RSSI ranging + multilateration (stateless)."""

    radio: RadioModel
    min_observers: int = MIN_OBSERVERS
    range_std_m: float = 0.0

    def __post_init__(self) -> None:
        """Reject fewer observers than multilateration needs."""
        if self.min_observers < MIN_OBSERVERS:
            raise ValueError(f"min_observers must be >= {MIN_OBSERVERS}")
        if not math.isfinite(self.range_std_m) or self.range_std_m < 0:
            raise ValueError("range_std_m must be finite and non-negative")

    def estimate(
        self, tx_sysid: int, t: float, receptions: Sequence[Reception]
    ) -> RIDEstimate | None:
        """Range each reception from its RSSI and multilaterate."""
        positions = [r.pos for r in receptions]
        ranges_m = [self.radio.range_m(r.rssi_dbm) for r in receptions]
        enu = multilaterate(positions, ranges_m)
        if enu is None:
            return None
        covariance = _range_position_covariance(
            enu, positions, ranges_m, self.radio, self.range_std_m
        )
        std = (
            math.sqrt(float(np.trace(np.asarray(covariance, dtype=np.float64))))
            if covariance is not None
            else None
        )
        return RIDEstimate(
            t=t,
            tx_sysid=tx_sysid,
            enu=enu,
            std_m=std,
            position_covariance_m2=covariance,
        )
