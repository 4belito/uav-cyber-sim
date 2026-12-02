"""Focused tests for Doppler UKF update diagnostics."""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path
from typing import Sequence
from unittest.mock import patch

import numpy as np

from simulator.entities.radio import RadioModel
from simulator.helpers.coordinates import ENU
from simulator.localization.doppler import DopplerFilter, DopplerUKF, UKFSettings
from simulator.localization.estimate import Reception, RIDEstimate
from simulator.localization.localizer import RIDLocalizer


class DopplerUpdateDiagnosticsTests(unittest.TestCase):
    """Verify NIS gate outcomes and the per-update diagnostic log."""

    def test_rejected_update_reports_nis_without_changing_track(self) -> None:
        """A gated update reports its innovation and leaves the prediction intact."""
        doppler_filter = DopplerFilter(
            UKFSettings(nis_gate=0.0, initial_position_std_m=10.0), 0.12
        )
        track = doppler_filter.initial(ENU(0.0, 0.0, 0.0), 1.0)
        original_mean = track.mean.copy()
        original_cov = track.cov.copy()
        observer_positions = np.array(
            [[100.0, 0.0, 0.0], [0.0, 100.0, 0.0], [0.0, 0.0, 100.0]]
        )
        observer_velocities = np.zeros((3, 3))

        result = doppler_filter.update(
            track,
            np.array([3.0, -2.0, 1.0]),
            observer_positions,
            observer_velocities,
        )

        self.assertFalse(result.accepted)
        self.assertGreater(result.nis, 0.0)
        self.assertEqual(len(result.innovation_hz), 3)
        np.testing.assert_array_equal(track.mean, original_mean)
        np.testing.assert_array_equal(track.cov, original_cov)

    def test_accepted_update_writes_innovations_and_observer_ages(self) -> None:
        """The estimator logs the measurements, NIS, and telemetry ages per beacon."""
        radio = RadioModel()
        estimator = DopplerUKF(
            radio, UKFSettings(nis_gate=None, initial_position_std_m=10.0)
        )
        receptions = [
            Reception(
                pos=ENU(100.0, 0.0, 0.0),
                vel=ENU(0.0, 1.0, 0.0),
                rssi_dbm=-50.0,
                doppler_hz=0.5,
                observer_sysid=1,
                state_age_s=0.02,
            ),
            Reception(
                pos=ENU(0.0, 100.0, 0.0),
                vel=ENU(-1.0, 0.0, 0.0),
                rssi_dbm=-51.0,
                doppler_hz=-0.2,
                observer_sysid=2,
                state_age_s=0.04,
            ),
            Reception(
                pos=ENU(0.0, 0.0, 100.0),
                vel=ENU(0.0, -1.0, 0.0),
                rssi_dbm=-52.0,
                doppler_hz=0.1,
                observer_sysid=3,
                state_age_s=0.06,
            ),
        ]

        with tempfile.TemporaryDirectory() as tmp_dir:
            path = Path(tmp_dir) / "doppler.jsonl"
            estimator.set_diagnostics_path(path)
            estimate = estimator.estimate(4, 1.0, receptions)

            self.assertIsNotNone(estimate)
            record = json.loads(path.read_text().splitlines()[0])

        self.assertTrue(record["accepted"])
        self.assertIsInstance(record["nis"], float)
        self.assertEqual(record["observer_sysids"], [1, 2, 3])
        self.assertEqual(record["observer_state_age_s"], [0.02, 0.04, 0.06])
        self.assertEqual(len(record["innovation_hz"]), 3)


class _CaptureEstimator:
    min_observers = 1

    def __init__(self) -> None:
        self.receptions: Sequence[Reception] = ()

    def estimate(
        self, tx_sysid: int, t: float, receptions: Sequence[Reception]
    ) -> RIDEstimate | None:
        self.receptions = receptions
        return None


class ObserverTelemetryAgeTests(unittest.TestCase):
    """Verify reception records include the age of the sampled observer state."""

    def test_localizer_records_age_at_reception(self) -> None:
        """Use the monotonic telemetry sample age, not cross-vehicle sim clocks."""
        estimator = _CaptureEstimator()
        localizer = RIDLocalizer(estimator)
        with patch(
            "simulator.localization.localizer.time.monotonic",
            side_effect=[10.0, 10.25],
        ):
            localizer.update_observer(1, ENU(1.0, 2.0, 3.0), ENU(0.1, 0.2, 0.3))
            localizer.add_reception(1, 4, 1_000_000, -50.0, 0.5)

        self.assertEqual(len(estimator.receptions), 1)
        self.assertEqual(estimator.receptions[0].observer_sysid, 1)
        self.assertAlmostEqual(estimator.receptions[0].state_age_s or 0.0, 0.25)


if __name__ == "__main__":
    unittest.main()
