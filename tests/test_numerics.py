"""Tests for shared numeric and coordinate helpers."""

from __future__ import annotations

import math
import unittest

import numpy as np

from simulator.entities.radio import SPEED_OF_LIGHT_MPS, RadioModel
from simulator.helpers.coordinates import ENU, GRA, LLA, GRAPose, LLAPose
from simulator.helpers.math import project_psd
from simulator.localization import rssi
from simulator.localization.game.model import GameParameters


class ProjectPSDTests(unittest.TestCase):
    """PSD projection shared by the Doppler UKF and the iLQ game."""

    def test_symmetric_with_floored_eigenvalues(self) -> None:
        """Symmetric with floored eigenvalues."""
        rng = np.random.default_rng(0)
        for eps in (0.0, 1e-6, 0.3):
            with self.subTest(eps=eps):
                m = rng.normal(size=(6, 6))
                out = project_psd(m, eps)
                np.testing.assert_allclose(out, out.T, atol=1e-12)
                self.assertGreaterEqual(np.linalg.eigvalsh(out).min(), eps - 1e-9)

    def test_keeps_psd_matrices(self) -> None:
        """Keeps psd matrices."""
        a = np.random.default_rng(1).normal(size=(4, 4))
        spd = a @ a.T + np.eye(4)
        np.testing.assert_allclose(project_psd(spd), spd, atol=1e-10)


class RSSIMultilaterationTests(unittest.TestCase):
    """RSSI range multilateration and its observation filter."""

    OBS = [ENU(0, 0, 0), ENU(100, 0, 5), ENU(0, 100, 10), ENU(100, 100, 30)]
    TARGET = ENU(40, 60, 20)

    def ranges(self) -> list[float]:
        """Return the exact observer-to-target ranges."""
        return [ENU.distance(o, self.TARGET) for o in self.OBS]

    def test_exact_ranges_recover_target(self) -> None:
        """Exact ranges recover target."""
        est = rssi.multilaterate(self.OBS, self.ranges())
        assert est is not None
        self.assertLess(ENU.distance(est, self.TARGET), 1e-6)

    def test_invalid_observations_are_dropped(self) -> None:
        """Invalid observations are dropped."""
        obs = [*self.OBS, ENU(50, -40, 2)]
        ranges = [*self.ranges(), ENU.distance(obs[-1], self.TARGET)]
        ranges[0] = float("nan")  # still 4 valid observers
        est = rssi.multilaterate(obs, ranges)
        assert est is not None
        self.assertLess(ENU.distance(est, self.TARGET), 1e-6)
        ranges[1] = -1.0  # now only 3
        self.assertIsNone(rssi.multilaterate(obs, ranges))

    def test_covariance_needs_four_observers(self) -> None:
        """Covariance needs four observers."""
        radio = RadioModel()
        cov = rssi._range_position_covariance(  # pyright: ignore[reportPrivateUsage]
            self.TARGET, self.OBS, self.ranges(), radio, 1.0
        )
        self.assertIsNotNone(cov)
        self.assertIsNone(
            rssi._range_position_covariance(  # pyright: ignore[reportPrivateUsage]
                self.TARGET, self.OBS[:3], self.ranges()[:3], radio, 1.0
            )
        )


class WavelengthTests(unittest.TestCase):
    """Carrier wavelength shared by the radio and game models."""

    def test_radio_and_game_agree(self) -> None:
        """Radio and game agree."""
        f = 2.437e9
        expected = SPEED_OF_LIGHT_MPS / f
        self.assertEqual(RadioModel(carrier_frequency_hz=f).wavelength_m, expected)
        self.assertEqual(GameParameters(carrier_frequency_hz=f).wavelength_m, expected)


class GlobalIntTests(unittest.TestCase):
    """MAVLink integer coordinate conversions."""

    def test_point_and_pose_convert_alike(self) -> None:
        """Point and pose convert alike."""
        lat, lon, alt = -35.1234567, 149.7654321, 12.3456
        expected = (int(lat * 1e7), int(lon * 1e7), int(alt * 1e3))
        for p in (
            LLA(lat, lon, alt),
            LLAPose(lat, lon, alt, 45.0),
            GRAPose(lat, lon, alt, 9),
        ):
            with self.subTest(type=type(p).__name__):
                self.assertEqual(p.to_global_int(), expected)
                self.assertEqual(p.to_global_int_alt_in_meters(), (*expected[:2], alt))

    def test_mission_item_altitude_is_meters(self) -> None:
        """Mission item altitude is meters."""
        g = GRA.from_msn_item_int(-351234567, 1497654321, 12.5)
        self.assertTrue(math.isclose(g.lat, -35.1234567))
        self.assertEqual(g.alt, 12.5)


if __name__ == "__main__":
    unittest.main()
