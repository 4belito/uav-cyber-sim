"""Score a run's `RIDEstimate`s against the transmitter's true track."""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from collections.abc import Sequence

    from numpy.typing import NDArray

    from simulator.helpers.coordinates import ENU
    from simulator.localization.estimate import RIDEstimate


def _rmse(values: NDArray[np.float64]) -> float:
    return float(np.sqrt(np.mean(values**2)))


@dataclass(frozen=True)
class LocalizationMetrics:
    """
    Per-estimate errors of a run's estimates against the transmitter's true track.

    Each error is the distance between an estimate and the true position at its
    beacon time `t`: 3-D, horizontal (East/North) and vertical (Up). `summary`
    reports the statistics (RMSE, mean, median, p95, max).
    """

    t: NDArray[np.float64]
    error_m: NDArray[np.float64]
    horizontal_error_m: NDArray[np.float64]
    vertical_error_m: NDArray[np.float64]

    def summary(self) -> str:
        """Return a printable table of the error statistics."""
        e = self.error_m
        rows = [
            ("estimates", f"{len(self.t)}"),
            ("RMSE 3-D", f"{_rmse(e):.2f} m"),
            ("RMSE horizontal", f"{_rmse(self.horizontal_error_m):.2f} m"),
            ("RMSE vertical", f"{_rmse(self.vertical_error_m):.2f} m"),
            ("mean error", f"{e.mean():.2f} m"),
            ("median error", f"{np.percentile(e, 50):.2f} m"),
            ("p95 error", f"{np.percentile(e, 95):.2f} m"),
            ("max error", f"{e.max():.2f} m"),
        ]
        return "\n".join(f"{name:<16} {value:>10}" for name, value in rows)


def localization_metrics(
    estimates: Sequence[RIDEstimate],
    truth_t: Sequence[float],
    truth_track: Sequence[ENU],
) -> LocalizationMetrics | None:
    """
    Score `estimates` against a true track (e.g. from `read_true_track_timed`).

    The truth is linearly interpolated at each estimate's beacon time; both use
    the transmitter's sim clock. Estimates outside the truth's time span are
    dropped. `None` if nothing is left to score.
    """
    if not estimates or len(truth_t) < 2:
        return None
    tt = np.asarray(truth_t, dtype=np.float64)
    order = np.argsort(tt)
    tt = tt[order]
    track = np.asarray(truth_track, dtype=np.float64).reshape(-1, 3)[order]
    t = np.asarray([e.t for e in estimates], dtype=np.float64)
    est = np.asarray([e.enu for e in estimates], dtype=np.float64).reshape(-1, 3)
    keep = (t >= tt[0]) & (t <= tt[-1])
    t, est = t[keep], est[keep]
    if len(t) == 0:
        return None
    truth = np.column_stack([np.interp(t, tt, track[:, k]) for k in range(3)])
    diff = est - truth
    return LocalizationMetrics(
        t=t,
        error_m=np.linalg.norm(diff, axis=1),
        horizontal_error_m=np.linalg.norm(diff[:, :2], axis=1),
        vertical_error_m=np.abs(diff[:, 2]),
    )
