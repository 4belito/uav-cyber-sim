"""
Doppler localization game: point-mass dynamics and information cost.

Ported from `rid_localization` (`differential_game/game_model.py`), generalized
from 3 observers to any number. The joint state stacks `[p, v]` (ENU, 6 values)
for every observer, then the spoofer last: `x = [o_1, ..., o_N, s]`, size
`6 (N + 1)`. Controls are accelerations: `(N, 3)` for the observers, `(3,)` for
the spoofer, each clipped by norm to its limit; speeds are clipped too.

The stage cost is the zero-sum objective the observers minimize and the spoofer
maximizes:

    -logdet(J(x) + εI) + γ_o ‖u_o‖² − γ_s ‖u_s‖²

where `J` is the instantaneous Fisher information of the observers' Doppler
measurements about the spoofer's position and velocity.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

import numpy as np
from numpy.typing import NDArray

from simulator.entities.radio import wavelength_m

if TYPE_CHECKING:
    from collections.abc import Sequence

FloatArray = NDArray[np.float64]


@dataclass(frozen=True)
class GameParameters:
    """
    The game's physics, limits and cost weights (defaults: `rid_localization`).

    - `dt` — planning step (s).
    - `carrier_frequency_hz` / `doppler_noise_std_hz` — the Doppler sensor model.
    - `fim_regularization` — `ε` added to the information matrix.
    - `*_accel_max` / `*_speed_max` — per-vehicle norm limits.
    - `gamma_observer` / `gamma_spoofer` — control-effort weights.
    - `information_scale` — weight of the `-logdet` information term.
    - `state_fd_step` — relative finite-difference step of the cost Hessian
      (a central difference of the analytic gradient).
    - `altitude_min` — the ground: no vehicle goes below this `z` (game units;
      `-inf`, the original's unbounded space, disables it). `GameSettings`
      sets it from `altitude_floor_m`.
    - `descent_speed_max` — fastest descent (game units; `inf`, the original,
      disables it). The speed limits bound the *total* speed, so without it a
      plan can dive at ~10 m/s while moving 15 m/s sideways, which flips a real
      copter. `GameSettings` sets it from `max_descent_mps`.
    """

    dt: float = 0.5
    carrier_frequency_hz: float = 2.437e9
    doppler_noise_std_hz: float = 1.0
    fim_regularization: float = 1.0e-6
    observer_accel_max: float = 2.0
    spoofer_accel_max: float = 2.0
    observer_speed_max: float = 15.0
    spoofer_speed_max: float = 15.0
    gamma_observer: float = 2.0e-3
    gamma_spoofer: float = 2.0e-3
    information_scale: float = 1.0
    state_fd_step: float = 1.0e-4
    altitude_min: float = float("-inf")
    descent_speed_max: float = float("inf")

    @property
    def wavelength_m(self) -> float:
        """Carrier wavelength `λ` (m)."""
        return wavelength_m(self.carrier_frequency_hz)


def n_observers(x: FloatArray) -> int:
    """Return the number of observers in joint state `x`."""
    return len(x) // 6 - 1


def clip_norm(v: FloatArray, limit: float) -> FloatArray:
    """Scale `v` down to norm `limit` if it is longer."""
    n = float(np.linalg.norm(v))
    if n <= limit or n <= 1e-12:
        return v.copy()
    return v * (limit / n)


def clip_rows(u: FloatArray, limit: float) -> FloatArray:
    """Clip each row of `u` (one vehicle's control per row) to norm `limit`."""
    return np.array([clip_norm(row, limit) for row in u.reshape(-1, 3)])


def step(
    x: FloatArray, u_o: FloatArray, u_s: FloatArray, p: GameParameters
) -> FloatArray:
    """
    Advance the joint state one `dt` with clipped accelerations and speeds.

    A vehicle never goes below `altitude_min`, and near it descends no faster
    than it can brake to a stop at its acceleration limit: plans stay flyable by
    a real copter, which can neither go underground nor stop instantly.
    """
    dt = p.dt
    accels = np.vstack(
        [clip_rows(u_o, p.observer_accel_max), clip_norm(u_s, p.spoofer_accel_max)]
    )
    xn = x.copy()
    n_vehicles = len(accels)
    for i in range(n_vehicles):
        b = 6 * i
        pos, vel, acc = x[b : b + 3], x[b + 3 : b + 6], accels[i]
        speed_max = p.spoofer_speed_max if i == n_vehicles - 1 else p.observer_speed_max
        xn[b : b + 3] = pos + vel * dt + 0.5 * acc * dt * dt
        xn[b + 3 : b + 6] = clip_norm(vel + acc * dt, speed_max)
        if np.isfinite(p.descent_speed_max):
            xn[b + 2] = max(float(xn[b + 2]), float(pos[2]) - p.descent_speed_max * dt)
            xn[b + 5] = max(float(xn[b + 5]), -p.descent_speed_max)
        if xn[b + 2] < p.altitude_min:
            xn[b + 2] = p.altitude_min
            xn[b + 5] = max(float(xn[b + 5]), 0.0)
        # Braking envelope: never descend faster than the vehicle can stop
        # (at its acceleration limit) before the floor. Without it a plan stops
        # dead on the floor, which a real copter overshoots.
        if xn[b + 5] < 0.0 and np.isfinite(p.altitude_min):
            a_max = p.spoofer_accel_max if i == n_vehicles - 1 else p.observer_accel_max
            height = max(float(xn[b + 2]) - p.altitude_min, 0.0)
            xn[b + 5] = max(float(xn[b + 5]), -float(np.sqrt(2.0 * a_max * height)))
    return xn


def rollout(
    x0: FloatArray, u_o: FloatArray, u_s: FloatArray, p: GameParameters
) -> FloatArray:
    """Return the `K+1` states under controls `u_o (K, N, 3)` and `u_s (K, 3)`."""
    xs = np.zeros((len(u_s) + 1, len(x0)))
    xs[0] = x0
    for k in range(len(u_s)):
        xs[k + 1] = step(xs[k], u_o[k], u_s[k], p)
    return xs


def fim(x: FloatArray, p: GameParameters) -> FloatArray:
    """Instantaneous Fisher information `(6, 6)` about the spoofer's `[p, v]`."""
    n = n_observers(x)
    obs = x[: 6 * n].reshape(n, 6)
    ps, vs = x[6 * n : 6 * n + 3], x[6 * n + 3 :]
    inv_var = 1.0 / max(p.doppler_noise_std_hz**2, 1e-12)
    j = np.zeros((6, 6))
    for i in range(n):
        r = ps - obs[i, :3]
        rho = max(float(np.linalg.norm(r)), 1e-8)
        e = r / rho
        q = vs - obs[i, 3:]
        dh_dp = -(1.0 / p.wavelength_m) * ((np.eye(3) - np.outer(e, e)) @ q) / rho
        dh_dv = -(1.0 / p.wavelength_m) * e
        h = np.concatenate([dh_dp, dh_dv])
        j += inv_var * np.outer(h, h)
    return j


def information_score(x: FloatArray, p: GameParameters) -> float:
    """Return `logdet(J(x) + εI)`; very negative if not positive-definite."""
    sign, value = np.linalg.slogdet(fim(x, p) + p.fim_regularization * np.eye(6))
    return float(value) if sign > 0 else -1e6


def stage_cost(
    x: FloatArray, u_o: FloatArray, u_s: FloatArray, p: GameParameters
) -> float:
    """Observers' cost (spoofer's reward) at one step."""
    return float(
        -p.information_scale * information_score(x, p)
        + p.gamma_observer * float(np.sum(u_o * u_o))
        - p.gamma_spoofer * float(np.sum(u_s * u_s))
    )


def _relative_states(xs: FloatArray) -> FloatArray:
    """Spoofer minus each observer, `[r, q]` per observer: `(..., N, 6)`."""
    n = xs.shape[-1] // 6 - 1
    vehicles = xs.reshape(*xs.shape[:-1], n + 1, 6)
    return vehicles[..., -1:, :] - vehicles[..., :-1, :]


def _doppler_jacobian(z: FloatArray, p: GameParameters) -> FloatArray:
    """
    Rows `h_i` of each observer's Doppler Jacobian (`(..., N, 6)`).

    `h_i` is the Doppler derivative w.r.t. the spoofer's `[p, v]`, a function of
    the relative state `z_i = [r, q]` (see `fim`).
    """
    r, q = z[..., :3], z[..., 3:]
    rho = np.maximum(np.linalg.norm(r, axis=-1, keepdims=True), 1e-8)
    e = r / rho
    eq = np.sum(e * q, axis=-1, keepdims=True)
    return -np.concatenate([(q - e * eq) / rho, e], axis=-1) / p.wavelength_m


def _information_gram(h: FloatArray, p: GameParameters) -> FloatArray:
    """
    `G = I + (w/ε) H Hᵀ` from the Jacobian rows `h (..., N, 6)`: `(..., N, N)`.

    `J + εI = εI + w HᵀH` (6×6) has rank-`N` information: with 3 observers its
    condition number is ~1e8, and solves through it leave ~1e-10 relative noise
    in the gradient, which the finite-difference Hessian amplifies to ~1e-5.
    The same quantities via the `N × N` Gram matrix are exact and well
    conditioned (matrix determinant lemma, Woodbury):

        logdet(εI + w HᵀH) = 6 log ε + logdet G,  (εI + w HᵀH)⁻¹ Hᵀ = Hᵀ G⁻¹ / ε
    """
    w = 1.0 / max(p.doppler_noise_std_hz**2, 1e-12)
    gram = np.einsum("...ik,...jk->...ij", h, h)
    out: FloatArray = np.eye(h.shape[-2]) + (w / p.fim_regularization) * gram
    return out


def information_costs(xs: FloatArray, p: GameParameters) -> FloatArray:
    """`-scale · logdet(J + εI)` for a batch of joint states `xs (..., nx)`."""
    g = _information_gram(_doppler_jacobian(_relative_states(xs), p), p)
    sign, value = np.linalg.slogdet(g)
    logdet = 6.0 * np.log(p.fim_regularization) + value
    out: FloatArray = -p.information_scale * np.where(sign > 0, logdet, -1e6)
    return out


def _information_gradient_z(z: FloatArray, p: GameParameters) -> FloatArray:
    """
    Analytic gradient of the information cost w.r.t. relative states `z (..., N, 6)`.

    With `M = εI + w Σ h_i h_iᵀ`: `∂(-logdet M)/∂z_i = -2w (∂h_i/∂z_i)ᵀ M⁻¹ h_i`,
    where the rows `M⁻¹ h_i` are `G⁻¹ H / ε` (see `_information_gram`).
    """
    r, q = z[..., :3], z[..., 3:]
    rho = np.maximum(np.linalg.norm(r, axis=-1, keepdims=True), 1e-8)
    e = r / rho
    eq = np.sum(e * q, axis=-1, keepdims=True)
    h = _doppler_jacobian(z, p)
    m_inv_h = np.linalg.solve(_information_gram(h, p), h) / p.fim_regularization
    # ∂h_i/∂z_i: (..., N, 6 rows of h, 6 cols of z)
    eye3 = np.eye(3)
    rho2 = rho[..., None]
    eq2 = eq[..., None]
    proj = eye3 - np.einsum("...i,...j->...ij", e, e)
    dhp_dr = (
        -np.einsum("...i,...j->...ij", q, e)
        - eq2 * eye3
        - np.einsum("...i,...j->...ij", e, q)
        + 3.0 * eq2 * np.einsum("...i,...j->...ij", e, e)
    ) / (rho2 * rho2)
    jac = np.zeros((*z.shape, 6))
    jac[..., :3, :3] = dhp_dr
    jac[..., :3, 3:] = proj / rho2
    jac[..., 3:, :3] = proj / rho2
    jac = -jac / p.wavelength_m
    inv_var = 1.0 / max(p.doppler_noise_std_hz**2, 1e-12)
    weight = -2.0 * inv_var * p.information_scale
    grad: FloatArray = weight * np.einsum("...nmk,...nm->...nk", jac, m_inv_h)
    return grad


def information_derivatives(
    xs: FloatArray, p: GameParameters
) -> tuple[FloatArray, FloatArray]:
    """
    Gradient `(K, nx)` and full Hessian `(K, nx, nx)` of the information cost.

    The cost depends only on the relative states `z = T x` (spoofer minus each
    observer), so derivatives are taken in `z` and mapped back with `T`. The
    gradient is analytic; the Hessian is a central difference of it (relative
    step `state_fd_step`), symmetrized. All steps are evaluated in one batch.
    """
    k, nx = xs.shape
    n = nx // 6 - 1
    nz = 6 * n
    z = _relative_states(xs).reshape(k, nz)
    d = p.state_fd_step * np.maximum(1.0, np.abs(z))  # (K, nz)
    perturb = d[:, :, None] * np.eye(nz)[None]  # (K, nz, nz): row a moves z_a
    zp = (z[:, None, :] + perturb).reshape(k, nz, n, 6)
    zm = (z[:, None, :] - perturb).reshape(k, nz, n, 6)
    gp = _information_gradient_z(zp, p).reshape(k, nz, nz)
    gm = _information_gradient_z(zm, p).reshape(k, nz, nz)
    h_z = (gp - gm) / (2.0 * d[:, :, None])
    h_z = 0.5 * (h_z + np.swapaxes(h_z, 1, 2))
    g_z = _information_gradient_z(z.reshape(k, n, 6), p).reshape(k, nz)
    t = np.zeros((nz, nx))  # z = T x
    for i in range(n):
        t[6 * i : 6 * i + 6, 6 * i : 6 * i + 6] = -np.eye(6)
        t[6 * i : 6 * i + 6, 6 * n :] = np.eye(6)
    grad: FloatArray = g_z @ t
    hess: FloatArray = np.einsum("ai,kab,bj->kij", t, h_z, t)
    return grad, hess


def joint_state(
    observers: Sequence[tuple[Sequence[float], Sequence[float]]],
    spoofer: tuple[Sequence[float], Sequence[float]],
) -> FloatArray:
    """Pack `(pos, vel)` pairs (observers first, spoofer last) into a joint state."""
    parts = [np.r_[pos, vel] for pos, vel in [*observers, spoofer]]
    return np.concatenate(parts).astype(np.float64)
