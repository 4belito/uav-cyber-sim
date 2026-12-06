"""Focused tests for localization uncertainty and the live Gazebo overlays."""

from __future__ import annotations

import math
import unittest
from contextlib import nullcontext
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

from simulator.config import Color
from simulator.entities.radio import RadioModel
from simulator.entities.simgcs import SimGCS
from simulator.helpers.coordinates import ENU
from simulator.localization.config import RSSILocalization
from simulator.localization.estimate import Reception, RIDEstimate
from simulator.localization.rssi import RSSIMultilateration
from simulator.sim import Simulator
from simulator.visualizer.gazebo.gazebo import Gazebo
from simulator.visualizer.gazebo.live_markers import LocalizationOverlay, TraceOverlay


class LocalizationUncertaintyTests(unittest.TestCase):
    """Test localization covariance records and their Gazebo representation."""

    def test_estimate_round_trip_and_legacy_record(self) -> None:
        """Read covariance records and preserve compatibility with old JSONL."""
        estimate = RIDEstimate(
            t=1.0,
            tx_sysid=5,
            enu=ENU(2.0, 3.0, 4.0),
            std_m=2.0,
            position_covariance_m2=(
                (1.0, 0.0, 0.0),
                (0.0, 1.0, 0.0),
                (0.0, 0.0, 2.0),
            ),
        )
        self.assertEqual(RIDEstimate.from_dict(estimate.to_dict()), estimate)

        legacy = RIDEstimate.from_dict(
            {"t": 1.0, "tx_sysid": 5, "enu": [2.0, 3.0, 4.0], "std_m": None}
        )
        self.assertIsNone(legacy.position_covariance_m2)

    def test_rssi_config_round_trip_and_legacy_defaults(self) -> None:
        """Serialize the extra range error while defaulting older configs to zero."""
        spec = RSSILocalization(RadioModel(), range_std_m=0.25)
        self.assertEqual(RSSILocalization.from_dict(spec.to_dict()), spec)

        legacy_data = spec.to_dict()
        del legacy_data["range_std_m"]
        self.assertEqual(RSSILocalization.from_dict(legacy_data).range_std_m, 0.0)

    def test_rssi_covariance_includes_range_error(self) -> None:
        """Increasing independent range error increases position covariance."""
        radio = RadioModel()
        target = ENU(2.0, 3.0, 4.0)
        positions = [
            ENU(0.0, 0.0, 0.0),
            ENU(10.0, 0.0, 0.0),
            ENU(0.0, 10.0, 0.0),
            ENU(0.0, 0.0, 10.0),
        ]
        receptions = [
            Reception(
                pos=position,
                vel=ENU(0.0, 0.0, 0.0),
                rssi_dbm=radio.rssi_dbm(ENU.distance(position, target)),
                doppler_hz=0.0,
            )
            for position in positions
        ]

        estimate_1m = RSSIMultilateration(radio, range_std_m=1.0).estimate(
            5, 1.0, receptions
        )
        estimate_2m = RSSIMultilateration(radio, range_std_m=2.0).estimate(
            5, 1.0, receptions
        )

        self.assertIsNotNone(estimate_1m)
        self.assertIsNotNone(estimate_2m)
        assert estimate_1m is not None and estimate_2m is not None
        self.assertIsNotNone(estimate_1m.position_covariance_m2)
        self.assertIsNotNone(estimate_2m.position_covariance_m2)
        covariance_1m = estimate_1m.position_covariance_m2
        covariance_2m = estimate_2m.position_covariance_m2
        assert covariance_1m is not None and covariance_2m is not None
        for i in range(3):
            self.assertTrue(
                math.isclose(covariance_2m[i][i], 4.0 * covariance_1m[i][i])
            )

    def test_covariance_draws_95_percent_ellipsoid(self) -> None:
        """Use all covariance eigenvalues for ellipsoid semi-axis lengths."""
        overlay = object.__new__(LocalizationOverlay)
        overlay.estimate_radius_m = 1.2
        overlay.min_radius_m = 0.3
        overlay.max_radius_m = 30.0
        estimate = RIDEstimate(
            t=1.0,
            tx_sysid=5,
            enu=ENU(0.0, 0.0, 0.0),
            position_covariance_m2=(
                (1.0, 0.0, 0.0),
                (0.0, 4.0, 0.0),
                (0.0, 0.0, 9.0),
            ),
        )

        axes, orientation = overlay._uncertainty_ellipsoid(estimate)

        self.assertAlmostEqual(axes[0], math.sqrt(7.814727903251179))
        self.assertAlmostEqual(axes[1], math.sqrt(4.0 * 7.814727903251179))
        self.assertAlmostEqual(axes[2], math.sqrt(9.0 * 7.814727903251179))
        self.assertAlmostEqual(orientation[0], 1.0)
        self.assertAlmostEqual(orientation[1], 0.0)
        self.assertAlmostEqual(orientation[2], 0.0)
        self.assertAlmostEqual(orientation[3], 0.0)


class SimulatorLocalizationOverlayTests(unittest.TestCase):
    """Test automatic overlay activation and the Gazebo opt-out."""

    def setUp(self) -> None:
        """Build a minimal configured simulator without launching processes."""
        self.visualizer = object.__new__(Gazebo)
        self.visualizer.show_localization = True
        self.visualizer.show_localization_ranges = True
        self.visualizer.show_traces = False
        self.gcs = SimGCS(name="localizer")
        self.gcs.add(RSSILocalization(RadioModel()))
        self.gcs.vehicles.append(
            SimpleNamespace(sysid=1, color=Color.GREEN, report_rid_rx=True)
        )
        self.oracle = SimpleNamespace(gcss={"localizer": self.gcs}, vehicles={})

    def test_run_registers_overlay_for_configured_gcs(self) -> None:
        """Start the automatic overlay with its observer and range settings."""
        with patch(
            "simulator.visualizer.gazebo.live_markers.LocalizationOverlay",
            return_value=nullcontext(),
        ) as overlay:
            self.visualizer.overlays(self.oracle)  # type: ignore[arg-type]

        overlay.assert_called_once_with(
            self.oracle,
            self.gcs,
            {1: Color.GREEN},
            show_ranges=True,
        )

    def test_gazebo_setting_disables_overlay(self) -> None:
        """Respect the Gazebo visualization opt-out."""
        self.visualizer.show_localization = False
        with patch(
            "simulator.visualizer.gazebo.live_markers.LocalizationOverlay"
        ) as overlay:
            self.assertEqual(self.visualizer.overlays(self.oracle), [])  # type: ignore[arg-type]
        overlay.assert_not_called()

    def test_run_enters_every_visualizer_overlay(self) -> None:
        """`Simulator.run()` keeps the visualizer's overlays up while flying."""
        simulator = object.__new__(Simulator)
        entered: list[str] = []

        class Probe:
            def __enter__(self) -> None:
                entered.append("in")

            def __exit__(self, *exc: object) -> None:
                entered.append("out")

        def fly(timeout: float | None) -> bool:
            entered.append("fly")
            return True

        simulator.visualizer = SimpleNamespace(overlays=lambda oracle: [Probe()])  # type: ignore[assignment]
        simulator.oracle = SimpleNamespace(run=fly)  # type: ignore[assignment]
        simulator.manifest = None
        simulator.unassigned_procs = {}
        with patch.object(Simulator, "launch"):
            self.assertTrue(simulator.run())
        self.assertEqual(entered, ["in", "fly", "out"])


class TraceOverlayTests(unittest.TestCase):
    """Test the live vehicle traces (`Gazebo(show_traces=...)`)."""

    def setUp(self) -> None:
        """Build a simulator with three known vehicles, launching nothing."""
        self.visualizer = object.__new__(Gazebo)
        self.visualizer.show_localization = False
        vehicles = {i: SimpleNamespace(color=Color.BLUE) for i in (1, 2, 3)}
        self.oracle = SimpleNamespace(vehicles=vehicles, gcss={})

    def _enter(self, show_traces: bool | frozenset[int]) -> MagicMock:
        self.visualizer.show_traces = show_traces
        with patch(
            "simulator.visualizer.gazebo.live_markers.TraceOverlay",
            return_value=nullcontext(),
        ) as overlay:
            self.visualizer.overlays(self.oracle)  # type: ignore[arg-type]
        return overlay

    def test_off_by_default(self) -> None:
        """`False` starts no overlay."""
        self._enter(False).assert_not_called()

    def test_true_traces_every_vehicle(self) -> None:
        """`True` traces every vehicle."""
        overlay = self._enter(True)
        overlay.assert_called_once_with(self.oracle, [1, 2, 3])

    def test_sysids_trace_only_known_ones(self) -> None:
        """A sysid list traces only those; an unknown sysid is warned about."""
        with self.assertLogs(level="WARNING"):
            overlay = self._enter(frozenset({3, 1, 9}))
        overlay.assert_called_once_with(self.oracle, [1, 3])

    def test_points_kept_only_after_min_step(self) -> None:
        """A hovering vehicle adds no points; one that moves does."""
        positions = {1: ENU(0.0, 0.0, 10.0)}
        oracle = SimpleNamespace(true_position=positions.get)
        overlay = TraceOverlay(oracle, [1, 2], min_step_m=0.5)  # type: ignore[arg-type]
        overlay._sample()
        positions[1] = ENU(0.2, 0.0, 10.0)
        overlay._sample()
        positions[1] = ENU(1.0, 0.0, 10.0)
        overlay._sample()
        self.assertEqual(
            list(overlay._trails[1]), [ENU(0.0, 0.0, 10.0), ENU(1.0, 0.0, 10.0)]
        )
        self.assertEqual(list(overlay._trails[2]), [])


if __name__ == "__main__":
    unittest.main()
