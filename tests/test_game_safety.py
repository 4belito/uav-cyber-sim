"""Tests for the Doppler game's altitude floor and descent limit."""

from __future__ import annotations

import unittest

import numpy as np

from simulator.helpers.coordinates import ENU
from simulator.localization.game.model import GameParameters, joint_state, rollout
from simulator.localization.game.player import PathHolder
from simulator.localization.game.policy import Case, GameSettings, Planner
from simulator.planner.actions.navigation import FollowPlan


def _state(z: float) -> np.ndarray:
    """One observer and the spoofer, both at altitude `z`, moving sideways."""
    return joint_state(
        [((0.0, 0.0, z), (15.0, 0.0, 0.0))], ((200.0, 0.0, z), (0.0, 0.0, 0.0))
    )


class PlannedDescentTests(unittest.TestCase):
    """Plans never descend faster than `descent_speed_max`, nor below the floor."""

    def test_rollout_respects_descent_and_floor(self) -> None:
        """Full-down accelerations: descent capped, altitude kept above the floor."""
        p = GameParameters(altitude_min=10.0, descent_speed_max=3.0)
        down = np.tile([0.0, 0.0, -2.0], (40, 1, 1))
        xs = rollout(_state(100.0), down, down[:, 0, :], p)
        vz = xs[:, [5, 11]]
        dz = np.diff(xs[:, [2, 8]], axis=0) / p.dt
        self.assertGreaterEqual(float(vz.min()), -3.0 - 1e-9)
        self.assertGreaterEqual(float(dz.min()), -3.0 - 1e-9)
        self.assertGreaterEqual(float(xs[:, [2, 8]].min()), 10.0 - 1e-9)

    def test_settings_set_the_limit_in_game_units(self) -> None:
        """`max_descent_mps` is world m/s: a scaled game divides it by `scale`."""
        settings = GameSettings(max_descent_mps=3.0).scaled(0.5)
        planner = Planner("observers", Case.OPTIMAL_OBSERVERS, 1, settings)
        self.assertAlmostEqual(planner.s.params.descent_speed_max, 6.0)
        unbounded = Planner(
            "observers", Case.OPTIMAL_OBSERVERS, 1, GameSettings(max_descent_mps=None)
        )
        self.assertEqual(unbounded.s.params.descent_speed_max, float("inf"))


class FollowPlanSafetyTests(unittest.TestCase):
    """`FollowPlan` clamps every setpoint, whatever the plan says."""

    def _step(self) -> FollowPlan:
        return FollowPlan(PathHolder(), 60.0, floor_m=10.0, max_descent_mps=3.0)

    def test_fast_descent_is_limited(self) -> None:
        """A plan diving at 10 m/s is commanded at 3 m/s."""
        pos, vel = self._step()._safe(ENU(0, 0, 50), ENU(15, 0, -10))  # pyright: ignore[reportPrivateUsage]
        self.assertEqual(pos, ENU(0, 0, 50))
        assert vel is not None
        self.assertEqual((vel.x, vel.z), (15, -3.0))

    def test_setpoint_below_floor_is_raised(self) -> None:
        """No setpoint below the floor, and no descent there."""
        pos, vel = self._step()._safe(ENU(1, 2, 4), ENU(0, 0, -1))  # pyright: ignore[reportPrivateUsage]
        self.assertEqual(pos, ENU(1, 2, 10.0))
        assert vel is not None
        self.assertEqual(vel.z, 0.0)

    def test_no_limits_pass_through(self) -> None:
        """Without limits the plan's setpoint is sent unchanged."""
        step = FollowPlan(PathHolder(), 60.0)
        pos, vel = step._safe(ENU(0, 0, -5), ENU(0, 0, -20))  # pyright: ignore[reportPrivateUsage]
        self.assertEqual((pos.z, vel.z if vel else None), (-5, -20))


if __name__ == "__main__":
    unittest.main()
