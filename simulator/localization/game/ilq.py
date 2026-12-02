"""
Iterative-LQ solver for the Doppler localization game.

Ported from `rid_localization` (`differential_game/ilq_zero_sum.py`), generalized
to any number of observers, and corrected. Each iteration takes the exact
(linear) point-mass dynamics and a quadratic model of the stage cost (analytic
gradient, full Hessian), runs a backward pass for each optimizing player's
feedforward and feedback gains, then a line-searched forward pass:

- `observer_best_response` — observers minimize the cost, spoofer fixed.
- `spoofer_best_response` — spoofer maximizes it, observers fixed.
- `zero_sum` — both at once (local saddle point).

Controls are `u_o (K, N, 3)` and `u_s (K, 3)` over a horizon of `K` steps.

Differences from the original, which made the maximizing spoofer step *towards*
a minimum (its curvature block came out positive from a diagonal Hessian floored
to positive values) and so plan moves that helped the observers:

- one cost and one value function per player (observers `ℓ`, spoofer `-ℓ`,
  the ILQGames formulation), so the maximizer's model is concave in its own
  controls instead of convex;
- the full state Hessian, including the observer-spoofer cross terms, made
  convex per player by projecting it onto the PSD cone (the original's
  diagonal floor did this crudely, and only with the observers' sign);
- the complete value recursion (with the control-cost terms);
- a backtracking line search: a step is kept only if it improves the cost for
  the player taking it. In the zero-sum case the players take best-response
  steps in turn, so the result is a local saddle (no unilateral improvement).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np

from simulator.localization.game.model import (
    FloatArray,
    GameParameters,
    clip_norm,
    clip_rows,
    information_costs,
    information_derivatives,
    rollout,
    step,
)

if TYPE_CHECKING:
    from collections.abc import Callable

_BACKTRACKS = 10  # line-search halvings before declaring no improving step


@dataclass(frozen=True)
class Solution:
    """
    A solved horizon: states `(K+1, 6(N+1))` and both players' controls.

    `converged` — the last step changed the controls by less than `tolerance`,
    or no step improved the cost any more (a local optimum to line-search
    precision). `objective` is the horizon cost (observers' cost, spoofer's
    reward).
    """

    states: FloatArray
    observer_controls: FloatArray
    spoofer_controls: FloatArray
    iterations: int
    converged: bool
    objective: float


def objective(
    xs: FloatArray, u_o: FloatArray, u_s: FloatArray, p: GameParameters
) -> float:
    """Horizon cost `Σ dt · stage_cost(x_k, u_k)` over the `K` controlled steps."""
    horizon = len(u_s)
    info = float(np.sum(information_costs(xs[:horizon], p)))
    effort = p.gamma_observer * float(np.sum(u_o * u_o)) - p.gamma_spoofer * float(
        np.sum(u_s * u_s)
    )
    return p.dt * (info + effort)


def _linear_matrices(n_obs: int, dt: float) -> tuple[FloatArray, FloatArray]:
    """State matrix `A` and joint control matrix `B = [B_o, B_s]`."""
    nx = 6 * (n_obs + 1)
    a = np.eye(nx)
    b = np.zeros((nx, 3 * (n_obs + 1)))
    block = np.vstack([0.5 * dt * dt * np.eye(3), dt * np.eye(3)])
    for vehicle in range(n_obs + 1):
        r = 6 * vehicle
        a[r : r + 3, r + 3 : r + 6] = dt * np.eye(3)
        b[r : r + 6, 3 * vehicle : 3 * vehicle + 3] = block
    return a, b


def _psd(m: FloatArray) -> FloatArray:
    """Project a symmetric matrix onto the positive semidefinite cone."""
    w, v = np.linalg.eigh(0.5 * (m + m.T))
    out: FloatArray = (v * np.maximum(w, 0.0)) @ v.T
    return out


def _backward(
    xs: FloatArray,
    u: FloatArray,
    p: GameParameters,
    n_obs: int,
    opt_o: bool,
    opt_s: bool,
) -> tuple[FloatArray, FloatArray]:
    """
    Joint feedforward `(K, nu)` and feedback `(K, nu, nx)` gains (ILQGames).

    Each optimizing player minimizes its own cost — observers `ℓ`, spoofer `-ℓ`
    — with its own value function. A player's model of its cost is convex: its
    information Hessian (`±∇²ℓ`, full, cross terms included) is projected onto
    the PSD cone and its effort weight is positive, so each value stays PSD and
    the recursion is stable. Gains solve the players' coupled stationarity
    conditions; a non-optimizing player keeps zero gains (fixed controls).
    """
    horizon, nu = u.shape
    no = 3 * n_obs
    nx = xs.shape[1]
    a, b = _linear_matrices(n_obs, p.dt)
    lx, lxx = information_derivatives(xs[:horizon], p)
    players = [
        (np.arange(no), 1.0, 2.0 * p.dt * p.gamma_observer) for _ in range(int(opt_o))
    ] + [
        (np.arange(no, nu), -1.0, 2.0 * p.dt * p.gamma_spoofer)
        for _ in range(int(opt_s))
    ]
    values = [(np.zeros((nx, nx)), np.zeros(nx)) for _ in players]
    k_ff = np.zeros((horizon, nu))
    k_fb = np.zeros((horizon, nu, nx))
    for k in range(horizon - 1, -1, -1):
        # Coupled stationarity: for each player i,
        # (R_i + B_iᵀ P_i B_i) δu_i + Σ_j≠i B_iᵀ P_i B_j δu_j
        #     = -(r_i + B_iᵀ s_i) - B_iᵀ P_i A δx
        rows = np.concatenate([idx for idx, _, _ in players])
        m = np.zeros((len(rows), len(rows)))
        rhs = np.zeros((len(rows), 1 + nx))
        offset = 0
        for (idx, _, r_w), (pv, sv) in zip(players, values, strict=True):
            bi = b[:, idx]
            sl = slice(offset, offset + len(idx))
            m[sl] = bi.T @ pv @ b[:, rows]
            m[sl, sl] += r_w * np.eye(len(idx))
            rhs[sl, 0] = r_w * u[k, idx] + bi.T @ sv
            rhs[sl, 1:] = bi.T @ pv @ a
            offset += len(idx)
        try:
            sol = -np.linalg.solve(m, rhs)
        except np.linalg.LinAlgError:
            sol = -np.linalg.pinv(m) @ rhs
        k_ff[k, rows] = sol[:, 0]
        k_fb[k, rows] = sol[:, 1:]
        a_cl = a + b @ k_fb[k]
        affine = b @ k_ff[k]
        for i, (idx, sign, r_w) in enumerate(players):
            pv, sv = values[i]
            ki, kf = k_fb[k, idx], k_ff[k, idx]
            q_x = p.dt * sign * lx[k]
            q_xx = p.dt * _psd(sign * lxx[k])
            new_p = q_xx + r_w * ki.T @ ki + a_cl.T @ pv @ a_cl
            new_s = q_x + ki.T @ (r_w * (kf + u[k, idx])) + a_cl.T @ (sv + pv @ affine)
            values[i] = (0.5 * (new_p + new_p.T), new_s)
    return k_ff, k_fb


def _forward(
    x0: FloatArray,
    xs: FloatArray,
    u: FloatArray,
    k_ff: FloatArray,
    k_fb: FloatArray,
    alphas: FloatArray,
    n_obs: int,
    p: GameParameters,
) -> tuple[FloatArray, FloatArray]:
    """
    Roll out `u + α k + K dx`, with a step size per control (`alphas (nu,)`).

    Controls with `α = 0` stay at their nominal values (no feedback either).
    """
    no = 3 * n_obs
    moves = alphas > 0
    new_xs = np.zeros_like(xs)
    new_xs[0] = x0
    new_u = u.copy()
    for k in range(len(u)):
        proposal = u[k] + alphas * k_ff[k] + k_fb[k] @ (new_xs[k] - xs[k])
        uk = np.where(moves, proposal, u[k])
        uo = clip_rows(uk[:no], p.observer_accel_max)
        us = clip_norm(uk[no:], p.spoofer_accel_max)
        new_u[k] = np.concatenate([uo.reshape(-1), us])
        new_xs[k + 1] = step(new_xs[k], uo, us, p)
    return new_xs, new_u


def _split(u: FloatArray, n_obs: int) -> tuple[FloatArray, FloatArray]:
    """Joint controls `(K, nu)` → `u_o (K, N, 3)`, `u_s (K, 3)`."""
    no = 3 * n_obs
    return u[:, :no].reshape(len(u), n_obs, 3), u[:, no:]


def _solve(
    x0: FloatArray,
    u_o: FloatArray,
    u_s: FloatArray,
    p: GameParameters,
    opt_o: bool,
    opt_s: bool,
    max_iterations: int,
    step_size: float,
    tolerance: float,
) -> Solution:
    n_obs = u_o.shape[1]
    no = 3 * n_obs
    u = np.concatenate([u_o.reshape(len(u_o), no), u_s], axis=1)
    xs = rollout(x0, u_o, u_s, p)
    cost = objective(xs, u_o, u_s, p)
    is_obs = np.arange(u.shape[1]) < no
    # (controls, plans observers?, plans spoofer?, does new cost beat old?)
    players: list[tuple[FloatArray, bool, bool, Callable[[float, float], bool]]] = []
    if opt_o:
        players.append((is_obs, True, False, lambda new, old: new < old))
    if opt_s:
        players.append((~is_obs, False, True, lambda new, old: new > old))

    def cost_of(xs_: FloatArray, u_: FloatArray) -> float:
        return objective(xs_, *_split(u_, n_obs), p)

    converged, iteration = False, 0
    for iteration in range(1, max_iterations + 1):
        # One line-searched best-response step per player, in turn (the other
        # player's controls fixed). In the zero-sum case this stops at a local
        # saddle: neither side can improve on its own.
        delta = 0.0
        for controls, plan_o, plan_s, improves in players:
            k_ff, k_fb = _backward(xs, u, p, n_obs, plan_o, plan_s)
            alpha = step_size
            for _ in range(_BACKTRACKS):
                new_xs, new_u = _forward(
                    x0, xs, u, k_ff, k_fb, alpha * controls, n_obs, p
                )
                new_cost = cost_of(new_xs, new_u)
                if improves(new_cost, cost):
                    delta = max(delta, float(np.max(np.abs(new_u - u))))
                    xs, u, cost = new_xs, new_u, new_cost
                    break
                alpha *= 0.5
        if delta < tolerance:  # (0 when nobody could improve)
            converged = True
            break
    final_o, final_s = _split(u, n_obs)
    return Solution(xs, final_o, final_s, iteration, converged, cost)


def observer_best_response(
    x0: FloatArray,
    u_o: FloatArray,
    fixed_u_s: FloatArray,
    p: GameParameters,
    max_iterations: int = 25,
    step_size: float = 1.0,
    tolerance: float = 1e-3,
) -> Solution:
    """Observers' best response (from warm start `u_o`) to fixed spoofer controls."""
    return _solve(
        x0, u_o, fixed_u_s, p, True, False, max_iterations, step_size, tolerance
    )


def spoofer_best_response(
    x0: FloatArray,
    fixed_u_o: FloatArray,
    u_s: FloatArray,
    p: GameParameters,
    max_iterations: int = 25,
    step_size: float = 1.0,
    tolerance: float = 1e-3,
) -> Solution:
    """Spoofer's best response (from warm start `u_s`) to fixed observer controls."""
    return _solve(
        x0, fixed_u_o, u_s, p, False, True, max_iterations, step_size, tolerance
    )


def zero_sum(
    x0: FloatArray,
    u_o: FloatArray,
    u_s: FloatArray,
    p: GameParameters,
    max_iterations: int = 25,
    step_size: float = 1.0,
    tolerance: float = 1e-3,
) -> Solution:
    """Both players at once: a local saddle point of the zero-sum game."""
    return _solve(x0, u_o, u_s, p, True, True, max_iterations, step_size, tolerance)
