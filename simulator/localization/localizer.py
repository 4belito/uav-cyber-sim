"""
GCS-side grouping of observer reception reports into per-beacon estimates.

A GCS's `LocalizationController` feeds the observers' `RID_RX` reports, plus
their own `GLOBAL_POSITION_INT` telemetry, into a `RIDLocalizer`, which groups
the reports per beacon and hands each complete group to its `BeaconEstimator`.

Every observer hearing one beacon reports the same beacon timestamp, so one
group is a true snapshot of the transmitter at that instant (only the
observers' own states are taken from their latest telemetry: a v1
approximation of ~1 m at 10 m/s).
"""

from __future__ import annotations

import json
import logging
import threading
from collections import defaultdict
from typing import TYPE_CHECKING

from simulator.localization.estimate import Reception

if TYPE_CHECKING:
    from pathlib import Path

    from simulator.helpers.coordinates import ENU
    from simulator.localization.estimate import BeaconEstimator, RIDEstimate

# An unsolved beacon is dropped once its transmitter's beacons are this much newer.
_MAX_GROUP_AGE_USEC = 2_000_000


class RIDLocalizer:
    """
    Thread-safe localizer shared by a GCS's per-vehicle monitor threads.

    Call `update_observer` with each observer's telemetry and `add_reception`
    with each `RID_RX` report. As soon as `estimator.min_observers` distinct
    observers have reported the same beacon, it goes to `estimator` and the
    estimate is (with `log_path`) written as one JSONL line; nothing is kept in
    memory. Beacons that never
    gather enough reports (e.g. heard by too few observers, or a late report of a
    solved beacon) are dropped as their transmitter moves on.

    Scales with fleet size: pending beacons are kept per transmitter in arrival
    order, so each report costs amortized O(1) (expired beacons are popped from
    the oldest end) and memory stays bounded by ~2 s of beacons per transmitter.
    """

    def __init__(
        self, estimator: BeaconEstimator, log_path: Path | None = None
    ) -> None:
        self.estimator = estimator
        self.log_path = log_path
        self._observer_state: dict[int, tuple[ENU, ENU]] = {}
        # tx sysid -> beacon time µs (arrival order) -> {observer sysid: reception}
        self._pending: defaultdict[int, dict[int, dict[int, Reception]]] = defaultdict(
            dict
        )
        self._lock = threading.Lock()
        if log_path is not None:
            log_path.parent.mkdir(parents=True, exist_ok=True)
            log_path.write_text("")  # one file per run

    def update_observer(self, sysid: int, pos: ENU, vel: ENU) -> None:
        """Record an observer's latest position and velocity."""
        with self._lock:
            self._observer_state[sysid] = (pos, vel)

    def add_reception(
        self,
        observer_sysid: int,
        tx_sysid: int,
        beacon_usec: int,
        rssi_dbm: float,
        doppler_hz: float,
    ) -> RIDEstimate | None:
        """
        Add one observer's report of one beacon; return an estimate if it completed one.

        Ignored when the observer's state is still unknown.
        """
        with self._lock:
            state = self._observer_state.get(observer_sysid)
            if state is None:
                return None
            beacons = self._pending[tx_sysid]
            _drop_expired(beacons, beacon_usec - _MAX_GROUP_AGE_USEC)
            group = beacons.setdefault(beacon_usec, {})
            group[observer_sysid] = Reception(*state, rssi_dbm, doppler_hz)
            if len(group) < self.estimator.min_observers:
                return None
            del beacons[beacon_usec]
            estimate = self.estimator.estimate(
                tx_sysid, beacon_usec / 1e6, list(group.values())
            )
            if estimate is not None:
                self._write(estimate)
        return estimate

    def _write(self, estimate: RIDEstimate) -> None:
        if self.log_path is None:
            return
        try:
            with self.log_path.open("a") as f:
                f.write(json.dumps(estimate.to_dict()) + "\n")
        except OSError as e:
            logging.error(f"RID localizer log error: {e}")


def _drop_expired(beacons: dict[int, dict[int, Reception]], cutoff: int) -> None:
    """Pop beacons older than `cutoff` from the oldest end (dicts keep order)."""
    while beacons:
        oldest = next(iter(beacons))
        if oldest >= cutoff:
            return
        del beacons[oldest]
