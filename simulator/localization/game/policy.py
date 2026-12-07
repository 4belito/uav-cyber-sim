"""
Policies for the Doppler localization game: the four cases and their planners.

Each side re-plans every `replan_s` over a horizon of `horizon_steps * dt`:

- **random** — a random acceleration `random_scale · N(0, I)` per vehicle,
  clipped to the limit and held until the next re-plan.
- **optimal** — an iLQ best response on the information cost (observers
  maximize the spoofer's Doppler information, the spoofer minimizes it). In the
  `zero_sum` case both are optimal and each side solves the joint game.

Information model (decentralized): a side plans from its own picture of the
joint state and assumes the other side keeps a constant velocity (zero
acceleration) unless the case is `zero_sum`. Nobody knows the opponent's future
random moves. Both sides draw their random sequence every re-plan in every case,
so the random sequences are identical across cases, as in `rid_localization`.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field, replace
from enum import StrEnum
from typing import TYPE_CHECKING, Any, Literal

import numpy as np

from simulator.helpers.coordinates import ENU
from simulator.localization.game import ilq
from simulator.localization.game.information import (
    AccumulatedObjective,
    observer_plan,
)
from simulator.localization.game.model import (
    FloatArray,
    GameParameters,
    clip_rows,
    rollout,
)

if TYPE_CHECKING:
    from simulator.localization.game.ilq import Solution

Side = Literal["observers", "spoofer"]
Policy = Literal["optimal", "random"]

# Per-side RNG offsets on top of `GameSettings.seed` (rid_localization's values).
_SEED_OFFSET: dict[Side, int] = {"observers": 101, "spoofer": 202}


class Case(StrEnum):
    """The four experiment cases: (observer policy, spoofer policy)."""

    RANDOM_RANDOM = "random_random"
    OPTIMAL_OBSERVERS = "optimal_observers"
    OPTIMAL_SPOOFER = "optimal_spoofer"
    ZERO_SUM = "zero_sum"

    @property
    def observer_policy(self) -> Policy:
        """Return the observers' policy in this case."""
        optimal = self in (Case.OPTIMAL_OBSERVERS, Case.ZERO_SUM)
        return "optimal" if optimal else "random"

    @property
    def spoofer_policy(self) -> Policy:
        """Return the spoofer's policy in this case."""
        optimal = self in (Case.OPTIMAL_SPOOFER, Case.ZERO_SUM)
        return "optimal" if optimal else "random"

    @property
    def label(self) -> str:
        """Return the plot label (rid_localization's names)."""
        return {
            Case.RANDOM_RANDOM: "Random / Random",
            Case.OPTIMAL_OBSERVERS: "Optimal Observer / Random",
            Case.OPTIMAL_SPOOFER: "Random / Evasive",
            Case.ZERO_SUM: "Zero-Sum",
        }[self]


@dataclass(frozen=True)
class GameSettings:
    """
    How the game is played (defaults: rid_localization's 4-case suite).

    - `params` — model, limits and cost weights (`GameParameters`).
    - `horizon_steps` — planning horizon in `params.dt` steps (16 × 0.5 = 8 s).
    - `replan_s` — re-plan period (s); also how long random controls are held.
    - `random_scale` — std-dev of random accelerations before clipping.
    - `max_iterations`, `step_size`, `tolerance` — iLQ solver settings
      (`step_size` is the line search's first try).
    - `seed` — base seed of the random policies.
    - `observer_objective` — `None`: the observers' optimal policy is the iLQ
      best response on instantaneous information (rid_localization's).
      `AccumulatedObjective`: minimize the spoofer's position uncertainty after
      the horizon, from the GCS's UKF covariance plus the planned Doppler
      measurements (`information.py`; `OPTIMAL_OBSERVERS` only). Its ranges are
      in game units, like `params`.
    - `altitude_floor_m` — lowest altitude any vehicle may be planned at (world
      metres above the ENU origin, i.e. the ground; `None`: unbounded, as in
      `rid_localization`). Without it the game sends copters hundreds of metres
      underground, which a real copter cannot follow. It is also a hard limit
      on what is flown: `FollowPlan` never commands a setpoint below it.
    - `max_descent_mps` — fastest descent a vehicle may be planned or commanded
      (world m/s; `None`: unbounded, as in `rid_localization`). A copter
      descending fast while moving fast sideways can lose control and fall.
    - `scale` — the world is this many times the game's size (`SCALE` in the
      notebooks). Planning always happens in the game's own units: states are
      divided by `scale` before solving and planned paths multiplied back, so a
      scaled scenario plays exactly the same game, just smaller.
    """

    params: GameParameters = field(default_factory=GameParameters)
    horizon_steps: int = 16
    replan_s: float = 2.0
    random_scale: float = 0.6
    max_iterations: int = 25
    step_size: float = 1.0
    tolerance: float = 1e-3
    seed: int = 42
    scale: float = 1.0
    altitude_floor_m: float | None = 10.0
    max_descent_mps: float | None = 3.0
    observer_objective: AccumulatedObjective | None = None

    def scaled(self, factor: float) -> GameSettings:
        """Return the same game played `factor` times smaller in space (same time)."""
        return replace(self, scale=self.scale * factor)

    def to_dict(self) -> dict[str, Any]:
        """Serialize for a plan spec or GCS config (JSON)."""
        return asdict(self)

    @classmethod
    def from_dict(cls, d: dict[str, Any]) -> GameSettings:
        """Rebuild from `to_dict` output."""
        rest = {k: v for k, v in d.items() if k not in ("params", "observer_objective")}
        objective = d.get("observer_objective")
        return cls(
            params=GameParameters(**d["params"]),
            observer_objective=(
                None if objective is None else AccumulatedObjective(**objective)
            ),
            **rest,
        )


@dataclass(frozen=True)
class PlannedPath:
    """
    One vehicle's planned path: states every `dt` from sim time `t0`.

    `at(t)` interpolates position and velocity at sim time `t` (clamped to the
    plan's span), the setpoint a `FollowPlan` step sends.
    """

    t0: float
    dt: float
    positions: FloatArray  # (K+1, 3)
    velocities: FloatArray  # (K+1, 3)

    def at(self, t: float) -> tuple[ENU, ENU]:
        """Return the planned (position, velocity) at sim time `t`."""
        s = (t - self.t0) / self.dt
        i = int(np.clip(np.floor(s), 0, len(self.positions) - 2))
        w = float(np.clip(s - i, 0.0, 1.0))
        pos = (1 - w) * self.positions[i] + w * self.positions[i + 1]
        vel = (1 - w) * self.velocities[i] + w * self.velocities[i + 1]
        return ENU(*pos.tolist()), ENU(*vel.tolist())


class Planner:
    """
    One side's planner: `plan(x0, t0)` returns the planned path of each of its
    vehicles (observers in sysid order, or the single spoofer).

    Keeps the previous solution as a warm start, shifted by the steps executed
    since (one re-plan period).
    """

    def __init__(
        self, side: Side, case: Case, n_observers: int, settings: GameSettings
    ) -> None:
        if settings.observer_objective is not None and case != Case.OPTIMAL_OBSERVERS:
            raise ValueError(
                "GameSettings.observer_objective applies to Case.OPTIMAL_OBSERVERS "
                f"only, not {case}"
            )
        self.side = side
        self.case = case
        self.n_obs = n_observers
        params = settings.params
        if settings.altitude_floor_m is not None:  # world metres -> game units
            floor = settings.altitude_floor_m / settings.scale
            params = replace(params, altitude_min=floor)
        if settings.max_descent_mps is not None:  # world m/s -> game units
            descent = settings.max_descent_mps / settings.scale
            params = replace(params, descent_speed_max=descent)
        self.s = replace(settings, params=params)
        self.policy: Policy = (
            case.observer_policy if side == "observers" else case.spoofer_policy
        )
        self._rng = np.random.default_rng(settings.seed + _SEED_OFFSET[side])
        k = settings.horizon_steps
        self._warm_o: FloatArray = np.zeros((k, n_observers, 3))
        self._warm_s: FloatArray = np.zeros((k, 3))
        self.last_solution: Solution | None = None  # of the latest optimal plan

    def plan(
        self, x0: FloatArray, t0: float, prior_cov: FloatArray | None = None
    ) -> list[PlannedPath]:
        """
        Plan from joint state `x0` (sim time `t0`); return own vehicles' paths.

        `prior_cov` — the planning side's covariance of the spoofer's `[p, v]`
        (world units); needed by `GameSettings.observer_objective`.
        """
        s, p, k = self.s, self.s.params, self.s.horizon_steps
        x0 = x0 / s.scale  # plan in the game's own units
        # Always draw, so random sequences match across cases.
        n_own = self.n_obs if self.side == "observers" else 1
        a_max = (
            p.observer_accel_max if self.side == "observers" else p.spoofer_accel_max
        )
        random_u = clip_rows(s.random_scale * self._rng.normal(size=(n_own, 3)), a_max)
        zeros_o: FloatArray = np.zeros((k, self.n_obs, 3))
        zeros_s: FloatArray = np.zeros((k, 3))
        if self.policy == "random":
            held = np.tile(random_u, (k, 1, 1))
            if self.side == "observers":
                states = rollout(x0, held, zeros_s, p)
            else:
                states = rollout(x0, zeros_o, held[:, 0, :], p)
        elif self.side == "observers" and s.observer_objective is not None:
            if prior_cov is None:
                raise ValueError("observer_objective needs the UKF's covariance")
            states, u_o, iterations, converged, value = observer_plan(
                x0,
                self._warm_o,
                p,
                s.observer_objective,
                prior_cov / s.scale**2,
                s.scale,
            )
            self.last_solution = ilq.Solution(
                states, u_o, zeros_s, iterations, converged, value
            )
            self._warm_o = _shift(u_o, round(s.replan_s / p.dt))
        else:
            sol = self._solve(x0, zeros_o, zeros_s)
            self.last_solution = sol
            states = sol.states
            shift = round(s.replan_s / p.dt)
            self._warm_o = _shift(sol.observer_controls, shift)
            self._warm_s = _shift(sol.spoofer_controls, shift)
        return self._paths(states, t0)

    def _solve(
        self, x0: FloatArray, zeros_o: FloatArray, zeros_s: FloatArray
    ) -> Solution:
        s, p = self.s, self.s.params
        it, step_size, tol = s.max_iterations, s.step_size, s.tolerance
        if self.case == Case.ZERO_SUM:
            return ilq.zero_sum(x0, self._warm_o, self._warm_s, p, it, step_size, tol)
        if self.side == "observers":
            return ilq.observer_best_response(
                x0, self._warm_o, zeros_s, p, it, step_size, tol
            )
        return ilq.spoofer_best_response(
            x0, zeros_o, self._warm_s, p, it, step_size, tol
        )

    def _paths(self, states: FloatArray, t0: float) -> list[PlannedPath]:
        dt = self.s.params.dt
        own = range(self.n_obs) if self.side == "observers" else [self.n_obs]
        world = states * self.s.scale  # back to world units
        return [
            PlannedPath(
                t0, dt, world[:, 6 * i : 6 * i + 3], world[:, 6 * i + 3 : 6 * i + 6]
            )
            for i in own
        ]


def _shift(u: FloatArray, steps: int) -> FloatArray:
    """Drop the first `steps` controls and repeat the last one at the end."""
    if steps <= 0:
        return u.copy()
    return np.concatenate([u[steps:], np.repeat(u[-1:], min(steps, len(u)), axis=0)])
