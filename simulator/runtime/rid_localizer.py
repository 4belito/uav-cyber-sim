"""
GCS-side Remote ID transmitter localization from observer RSSI reports.

Observers (`SimVehicle.report_rid_rssi`) report the RSSI of every beacon they
hear (see `simulator.runtime.vehicle.rssi_reporter`). A GCS with
`SimGCS.localize_rid` feeds those reports, plus the observers' own
`GLOBAL_POSITION_INT` telemetry, into a `RIDLocalizer`:

    RSSI --RadioModel.range_m--> range --multilaterate--> transmitter position

The math is ported from `rid_localization` (`localization/multilateration.py`,
`RangeMultilateration`): linearized 3-D range multilateration, which needs at
least four observers for a unique solution.

Measurements are grouped per transmission: every observer hearing one beacon
reports the same beacon timestamp, so one group is a true snapshot of where
the transmitter was at that instant (only the observers' positions are taken
from their latest telemetry: a v1 approximation of ~1 m at 10 m/s).
"""

from __future__ import annotations

import json
import logging
import threading
from collections import defaultdict
from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from simulator.helpers.coordinates import ENU

if TYPE_CHECKING:
    from collections.abc import Sequence
    from pathlib import Path

    from numpy.typing import NDArray

    from simulator.entities.radio import RadioModel

MIN_OBSERVERS = 4  # unconstrained linearized 3-D multilateration needs >= 4
# An unsolved beacon is dropped once its transmitter's beacons are this much newer.
_MAX_GROUP_AGE_USEC = 2_000_000


def multilaterate(positions: Sequence[ENU], ranges_m: Sequence[float]) -> ENU | None:
    """
    Solve `||x - p_i|| = r_i` for `x` by linearized least squares.

    Subtracting the first observer's equation from the others eliminates
    `||x||^2`, leaving `2 (p_i - p_0)^T x = ||p_i||^2 - ||p_0||^2 + r_0^2 - r_i^2`.
    Non-finite or non-positive ranges are dropped first. Returns `None` when
    fewer than four observers remain or the geometry is degenerate (rank < 3).
    """
    p: NDArray[np.float64] = np.asarray(positions, dtype=np.float64).reshape(-1, 3)
    r: NDArray[np.float64] = np.asarray(ranges_m, dtype=np.float64)
    valid = np.all(np.isfinite(p), axis=1) & np.isfinite(r) & (r > 0.0)
    p, r = p[valid], r[valid]
    if len(p) < MIN_OBSERVERS:
        return None
    a: NDArray[np.float64] = 2.0 * (p[1:] - p[0])
    b: NDArray[np.float64] = (
        np.sum(p[1:] ** 2, axis=1) - float(p[0] @ p[0]) + r[0] ** 2 - r[1:] ** 2
    )
    if np.linalg.matrix_rank(a) < 3:
        return None
    x = np.linalg.lstsq(a, b, rcond=None)[0]
    return ENU(*x.tolist())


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
    """

    t: float
    tx_sysid: int
    enu: ENU


class RIDLocalizer:
    """
    Thread-safe RSSI localizer shared by a GCS's per-vehicle monitor threads.

    Call `update_observer` with each observer's position telemetry and
    `add_rssi` with each `RID_RSSI` report. As soon as `min_observers` distinct
    observers have reported the same beacon, it is solved and (with `log_path`)
    written as one JSONL line; nothing is kept in memory. Beacons that never
    gather enough reports (e.g. heard by too few observers, or a late report of a
    solved beacon) are dropped as their transmitter moves on.

    Scales with fleet size: pending beacons are kept per transmitter in arrival
    order, so each report costs amortized O(1) (expired beacons are popped from
    the oldest end) and memory stays bounded by ~2 s of beacons per transmitter.
    """

    def __init__(
        self,
        radio: RadioModel,
        min_observers: int = MIN_OBSERVERS,
        log_path: Path | None = None,
    ) -> None:
        if min_observers < MIN_OBSERVERS:
            raise ValueError(f"min_observers must be >= {MIN_OBSERVERS}")
        self.radio = radio
        self.min_observers = min_observers
        self.log_path = log_path
        self._observer_pos: dict[int, ENU] = {}
        # tx sysid -> beacon time µs (arrival order) -> {observer sysid: (pos, range)}
        self._pending: defaultdict[int, dict[int, dict[int, tuple[ENU, float]]]] = (
            defaultdict(dict)
        )
        self._lock = threading.Lock()
        if log_path is not None:
            log_path.parent.mkdir(parents=True, exist_ok=True)
            log_path.write_text("")  # one file per run

    def update_observer(self, sysid: int, pos: ENU) -> None:
        """Record an observer's latest position."""
        with self._lock:
            self._observer_pos[sysid] = pos

    def add_rssi(
        self, observer_sysid: int, tx_sysid: int, beacon_usec: int, rssi_dbm: float
    ) -> RIDEstimate | None:
        """
        Add one observer's RSSI of one beacon; return an estimate if it completed one.

        Ignored when the observer's position is still unknown.
        """
        with self._lock:
            pos = self._observer_pos.get(observer_sysid)
            if pos is None:
                return None
            beacons = self._pending[tx_sysid]
            _drop_expired(beacons, beacon_usec - _MAX_GROUP_AGE_USEC)
            group = beacons.setdefault(beacon_usec, {})
            group[observer_sysid] = (pos, self.radio.range_m(rssi_dbm))
            if len(group) < self.min_observers:
                return None
            del beacons[beacon_usec]
            enu = multilaterate(
                [p for p, _ in group.values()], [r for _, r in group.values()]
            )
            if enu is None:
                return None
            estimate = RIDEstimate(t=beacon_usec / 1e6, tx_sysid=tx_sysid, enu=enu)
            self._write(estimate)
        return estimate

    def _write(self, estimate: RIDEstimate) -> None:
        if self.log_path is None:
            return
        record = {"t": estimate.t, "tx_sysid": estimate.tx_sysid, "enu": estimate.enu}
        try:
            with self.log_path.open("a") as f:
                f.write(json.dumps(record) + "\n")
        except OSError as e:
            logging.error(f"RID localizer log error: {e}")


def _drop_expired(
    beacons: dict[int, dict[int, tuple[ENU, float]]], cutoff: int
) -> None:
    """Pop beacons older than `cutoff` from the oldest end (dicts keep order)."""
    while beacons:
        oldest = next(iter(beacons))
        if oldest >= cutoff:
            return
        del beacons[oldest]


def read_rid_estimates(log_path: Path) -> list[RIDEstimate]:
    """Read back the estimates a `RIDLocalizer` logged; empty if no log exists."""
    if not log_path.exists():
        return []
    with log_path.open() as f:
        return [
            RIDEstimate(t=d["t"], tx_sysid=d["tx_sysid"], enu=ENU(*d["enu"]))
            for d in map(json.loads, f)
        ]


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
