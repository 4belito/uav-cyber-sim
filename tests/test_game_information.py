"""Tests for the Doppler game's information cost and accumulated-information planner."""

from __future__ import annotations

import unittest

import numpy as np

from simulator.localization.game import information as info
from simulator.localization.game.model import (
    FloatArray,
    GameParameters,
    information_costs,
    information_derivatives,
    joint_state,
    rollout,
)
from simulator.localization.game.policy import Case, GameSettings, Planner

_PARAMS = GameParameters()
_HORIZON = 16


def _state() -> FloatArray:
    """rid_localization's initial state (3 observers + spoofer)."""
    return joint_state(
        [
            ((220.0, 0.0, 120.0), (0.0, 8.0, 0.0)),
            ((-110.0, 190.0, 140.0), (-6.9, -4.0, 0.0)),
            ((-110.0, -190.0, 100.0), (6.9, -4.0, 0.0)),
        ],
        ((0.0, 0.0, 80.0), (5.0, 2.0, 0.2)),
    )


def _prior() -> FloatArray:
    return np.diag([300.0**2] * 3 + [10.0**2] * 3)


class InformationCostTests(unittest.TestCase):
    """The Gram-form information cost is exact and well conditioned."""

    def test_cost_matches_the_6x6_logdet(self) -> None:
        """`information_costs` equals `-logdet(J + εI)` computed directly."""
        x = _state()
        n = 3
        obs = x[: 6 * n].reshape(n, 6)
        r = x[18:21] - obs[:, :3]
        rho = np.linalg.norm(r, axis=1, keepdims=True)
        e = r / rho
        q = x[21:24] - obs[:, 3:]
        h_p = (q - e * np.sum(e * q, axis=1, keepdims=True)) / rho
        h = -np.hstack([h_p, e]) / _PARAMS.wavelength_m
        m = h.T @ h / _PARAMS.doppler_noise_std_hz**2
        m += _PARAMS.fim_regularization * np.eye(6)
        expected = -np.linalg.slogdet(m)[1]
        got = float(information_costs(x[None], _PARAMS)[0])
        self.assertAlmostEqual(got, expected, delta=1e-6 * abs(expected))

    def test_derivatives_do_not_amplify_rounding(self) -> None:
        """A 1e-12 state change moves the Hessian by ~rounding, not ~1e-5."""
        xs = rollout(
            _state(), np.zeros((_HORIZON, 3, 3)), np.zeros((_HORIZON, 3)), _PARAMS
        )
        moved = xs.copy()
        moved[:, 0] += 1e-12
        _, h0 = information_derivatives(xs, _PARAMS)
        _, h1 = information_derivatives(moved, _PARAMS)
        self.assertLess(np.max(np.abs(h1 - h0)) / np.max(np.abs(h0)), 1e-8)


class AccumulatedObjectiveTests(unittest.TestCase):
    """The accumulated-information planner's gradient and output."""

    def test_adjoint_gradient_matches_finite_differences(self) -> None:
        """`observer_plan`'s analytic gradient agrees with central differences."""
        objective = info.AccumulatedObjective()
        f = info._Objective(_PARAMS, objective, _prior(), 3, _HORIZON)  # pyright: ignore[reportPrivateUsage]
        still = np.zeros((_HORIZON, 3))
        u = 0.3 * np.random.default_rng(1).normal(size=(_HORIZON, 3, 3))

        def total(v: FloatArray) -> float:
            return f(rollout(_state(), v, still, _PARAMS))[0]

        _, grad_x = f(rollout(_state(), u, still, _PARAMS))
        # Adjoint through the linear dynamics (as `observer_plan` does).
        lam = np.zeros((4, 6))
        grad = np.zeros_like(u)
        dt = _PARAMS.dt
        for k in range(_HORIZON - 1, -1, -1):
            propagated = lam.copy()
            propagated[:, 3:] += dt * lam[:, :3]
            lam = grad_x[k + 1].reshape(4, 6) + propagated
            grad[k] = 0.5 * dt * dt * lam[:3, :3] + dt * lam[:3, 3:]
        numeric = np.zeros_like(u)
        for idx in np.ndindex(*u.shape):
            up, um = u.copy(), u.copy()
            up[idx] += 1e-6
            um[idx] -= 1e-6
            numeric[idx] = (total(up) - total(um)) / 2e-6
        err = np.max(np.abs(numeric - grad)) / np.max(np.abs(numeric))
        self.assertLess(err, 1e-4)

    def test_plan_reduces_uncertainty_and_respects_limits(self) -> None:
        """The planned controls beat holding still and stay within the limit."""
        objective = info.AccumulatedObjective()
        still_o = np.zeros((_HORIZON, 3, 3))
        states, u, _, _, value = info.observer_plan(
            _state(), still_o, _PARAMS, objective, _prior()
        )
        f = info._Objective(_PARAMS, objective, _prior(), 3, _HORIZON)  # pyright: ignore[reportPrivateUsage]
        idle = f(rollout(_state(), still_o, np.zeros((_HORIZON, 3)), _PARAMS))[0]
        self.assertLess(value, idle)
        self.assertLessEqual(
            float(np.max(np.linalg.norm(u, axis=-1))),
            _PARAMS.observer_accel_max + 1e-9,
        )
        self.assertEqual(states.shape, (_HORIZON + 1, 24))

    def test_planner_needs_the_covariance_and_the_right_case(self) -> None:
        """The objective is only for OPTIMAL_OBSERVERS and needs `prior_cov`."""
        settings = GameSettings(observer_objective=info.AccumulatedObjective())
        with self.assertRaises(ValueError):
            Planner("observers", Case.ZERO_SUM, 3, settings)
        planner = Planner("observers", Case.OPTIMAL_OBSERVERS, 3, settings)
        with self.assertRaises(ValueError):
            planner.plan(_state(), 0.0)
        paths = planner.plan(_state(), 0.0, _prior())
        self.assertEqual(len(paths), 3)

    def test_settings_round_trip(self) -> None:
        """`GameSettings` with an objective survives `to_dict`/`from_dict`."""
        settings = GameSettings(
            observer_objective=info.AccumulatedObjective(range_keep_m=None)
        )
        self.assertEqual(GameSettings.from_dict(settings.to_dict()), settings)
        self.assertEqual(
            GameSettings.from_dict(GameSettings().to_dict()), GameSettings()
        )


if __name__ == "__main__":
    unittest.main()
