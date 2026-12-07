"""
Observers' best response on *accumulated* information (`AccumulatedObjective`).

The default observer objective (`ilq`) sums `-logdet(J_k + εI)` of the
instantaneous Doppler information `J_k`. With 3 observers `J_k` has rank 3 and
is dominated by the velocity rows `e_i / λ` (range-independent), so it mostly
rewards mutually orthogonal lines of sight and barely sees the spoofer's
position: observers drift kilometres away and the UKF error stalls.

This objective plans for what the GCS's UKF will actually know at the end of
the horizon: the information about the spoofer's end state `x_T`, from the
UKF's current covariance `P₀` plus the Doppler measurements along the plan,

    M = P₀⁻¹ + w Σ_k Φ_kᵀ H_kᵀ H_k Φ_k,    w = measurement_hz · dt / σ²,

with `Φ_k` the constant-velocity map from `x_T` back to step `k`, and it
minimizes the spoofer's *position* uncertainty `logdet((M⁻¹)_pp)`. Optional
range keeping (`range_keep_m`) adds a soft penalty beyond that range: it keeps
the formation from drifting, which damps deterministic perturbations.

The spoofer is assumed to keep a constant velocity (as in the default best
response). Controls are optimized by projected gradient (analytic adjoint
through the linear dynamics, Barzilai-Borwein steps, Armijo backtracking),
each row projected onto the acceleration limit; rollouts use the full `step`
(speed limit, floor), as `ilq` does.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from simulator.localization.game.model import (
    FloatArray,
    GameParameters,
    clip_rows,
    rollout,
)


@dataclass(frozen=True)
class AccumulatedObjective:
    """
    Settings of the accumulated-information observer objective (game units).

    - `measurement_hz` — Doppler measurements per second per observer the
      objective assumes (the Remote ID beacon rate).
    - `velocity_std_mps` — observer velocity error behind each measurement, as
      `UKFSettings.velocity_std_mps` (world m/s, not scaled): the objective's
      measurement variance is the UKF's, `σ_D² + (σ_v / λ)²`, so it does not
      overrate geometry the filter cannot use.
    - `range_keep_m` — soft maximum observer-spoofer range (`None`: off).
    - `range_keep_weight` — weight of `Σ max(0, ρ - range_keep_m)²` per step.
    - `range_min_m` — soft minimum observer-spoofer range (`None`: off): up
      close the geometry changes faster than the UKF can follow, and a copter
      would risk hitting the spoofer.
    - `range_min_weight` — weight of `Σ max(0, range_min_m - ρ)²` per step.
    - `max_iterations` — projected-gradient iterations per plan.
    """

    measurement_hz: float = 5.0
    velocity_std_mps: float = 0.0
    range_keep_m: float | None = 200.0
    range_keep_weight: float = 1.0e-4
    range_min_m: float | None = 100.0
    range_min_weight: float = 1.0e-2
    max_iterations: int = 60


def _relative(xs: FloatArray, n_obs: int) -> FloatArray:
    """Spoofer minus each observer, `[r, q]`: `(K, N, 6)`."""
    vehicles = xs.reshape(len(xs), n_obs + 1, 6)
    return vehicles[:, -1:, :] - vehicles[:, :-1, :]


def _jacobian_and_derivative(
    z: FloatArray, wavelength_m: float
) -> tuple[FloatArray, FloatArray]:
    """Doppler rows `h (K, N, 6)` and `∂h/∂z (K, N, 6, 6)` at relative states `z`."""
    r, q = z[..., :3], z[..., 3:]
    rho = np.maximum(np.linalg.norm(r, axis=-1, keepdims=True), 1e-8)
    e = r / rho
    eq = np.sum(e * q, axis=-1, keepdims=True)
    h = -np.concatenate([(q - e * eq) / rho, e], axis=-1) / wavelength_m
    eye3 = np.eye(3)
    rho2, eq2 = rho[..., None], eq[..., None]
    ee = np.einsum("...i,...j->...ij", e, e)
    dhp_dr = (
        -np.einsum("...i,...j->...ij", q, e)
        - eq2 * eye3
        - np.einsum("...i,...j->...ij", e, q)
        + 3.0 * eq2 * ee
    ) / (rho2 * rho2)
    jac = np.zeros((*z.shape, 6))
    jac[..., :3, :3] = dhp_dr
    jac[..., :3, 3:] = (eye3 - ee) / rho2
    jac[..., 3:, :3] = (eye3 - ee) / rho2
    return h, -jac / wavelength_m


class _Objective:
    """`f(xs)` and `∂f/∂xs` for one plan (fixed prior and horizon)."""

    def __init__(
        self,
        p: GameParameters,
        objective: AccumulatedObjective,
        prior_cov: FloatArray,
        n_obs: int,
        horizon: int,
        scale: float = 1.0,
    ) -> None:
        self.p, self.o, self.n = p, objective, n_obs
        self.prior_info = np.linalg.inv(prior_cov)
        # Velocity error is absolute in the world: `1/scale` times larger in game units.
        velocity_hz = objective.velocity_std_mps / scale / p.wavelength_m
        var = max(p.doppler_noise_std_hz**2 + velocity_hz**2, 1e-12)
        self.w = objective.measurement_hz * p.dt / var
        phi = np.tile(np.eye(6), (horizon + 1, 1, 1))
        for k in range(horizon + 1):  # x_k = Φ_k x_T under constant velocity
            phi[k, :3, 3:] = (k - horizon) * p.dt * np.eye(3)
        self.phi = phi[1:]  # information from the states after each step

    def __call__(self, xs: FloatArray) -> tuple[float, FloatArray]:
        n = self.n
        z = _relative(xs[1:], n)
        h, dh_dz = _jacobian_and_derivative(z, self.p.wavelength_m)
        h_end = np.einsum("kni,kij->knj", h, self.phi)  # rows in end-state coordinates
        info = self.prior_info + self.w * np.einsum("kni,knj->ij", h_end, h_end)
        cov = np.linalg.inv(info)
        cov_pp = cov[:3, :3]
        value = float(np.linalg.slogdet(cov_pp)[1])
        # d logdet(S_pp) / dM = -S E S_pp⁻¹ Eᵀ S, then through h ↦ Φ_kᵀ h hᵀ Φ_k.
        d_info = -cov[:, :3] @ np.linalg.inv(cov_pp) @ cov[:3, :]
        weight = np.einsum("kij,jl,kml->kim", self.phi, d_info, self.phi)
        df_dh = 2.0 * self.w * np.einsum("kij,knj->kni", weight, h)
        df_dz = np.einsum("knij,kni->knj", dh_dz, df_dh)
        r = z[..., :3]
        rho = np.maximum(np.linalg.norm(r, axis=-1), 1e-9)
        # Soft range limits: weight · max(0, signed excess)², pushed along r.
        for bound, weight, sign in (
            (self.o.range_keep_m, self.o.range_keep_weight, 1.0),
            (self.o.range_min_m, self.o.range_min_weight, -1.0),
        ):
            if bound is None:
                continue
            excess = np.maximum(sign * (rho - bound), 0.0)
            value += weight * float(np.sum(excess**2))
            df_dz[..., :3] += (sign * 2.0 * weight * excess / rho)[..., None] * r
        grad = np.zeros_like(xs)
        grad[1:, : 6 * n] = -df_dz.reshape(len(z), 6 * n)
        grad[1:, 6 * n :] = df_dz.sum(axis=1)
        return value, grad


def observer_plan(
    x0: FloatArray,
    u_o: FloatArray,
    p: GameParameters,
    objective: AccumulatedObjective,
    prior_cov: FloatArray,
    scale: float = 1.0,
) -> tuple[FloatArray, FloatArray, int, bool, float]:
    """
    Plan the observers from warm start `u_o (K, N, 3)`, spoofer at constant velocity.

    `prior_cov` is the UKF's covariance of the spoofer's `[p, v]` (game units);
    `scale` is `GameSettings.scale` (converts `velocity_std_mps` to game units).
    Returns states `(K+1, nx)`, controls, iterations, whether it converged (the
    last step changed no control by more than 1e-5), and the objective value.
    """
    horizon, n_obs = u_o.shape[:2]
    still = np.zeros((horizon, 3))
    f_info = _Objective(p, objective, prior_cov, n_obs, horizon, scale)
    dt, effort = p.dt, p.gamma_observer * p.dt

    def project(u: FloatArray) -> FloatArray:
        return clip_rows(u, p.observer_accel_max).reshape(u.shape)

    def evaluate(u: FloatArray) -> tuple[float, FloatArray]:
        xs = rollout(x0, u, still, p)
        value, grad_x = f_info(xs)
        grad_u = 2.0 * effort * u
        # Adjoint of x_{k+1} = A x_k + B u_k: λ_{k+1} = ∂f/∂x_{k+1} + Aᵀ λ_{k+2},
        # ∂f/∂u_k = Bᵀ λ_{k+1}. Per vehicle, Aᵀ adds dt·λ_pos to λ_vel.
        lam = np.zeros((n_obs + 1, 6))
        for k in range(horizon - 1, -1, -1):
            propagated = lam.copy()
            propagated[:, 3:] += dt * lam[:, :3]
            lam = grad_x[k + 1].reshape(n_obs + 1, 6) + propagated
            grad_u[k] += 0.5 * dt * dt * lam[:n_obs, :3] + dt * lam[:n_obs, 3:]
        return value + effort * float(np.sum(u * u)), grad_u

    u = project(u_o.copy())
    value, grad = evaluate(u)
    step = 1.0 / (float(np.max(np.abs(grad))) + 1e-12)
    converged, iteration = False, 0
    for iteration in range(1, objective.max_iterations + 1):
        for _ in range(20):  # Armijo backtracking on the projected step
            new_u = project(u - step * grad)
            new_value, new_grad = evaluate(new_u)
            if new_value <= value - 1e-4 * float(np.sum(grad * (u - new_u))):
                break
            step *= 0.5
        else:
            converged = True  # no descent left at any measurable step
            break
        s, y = (new_u - u).ravel(), (new_grad - grad).ravel()
        u, value, grad = new_u, new_value, new_grad
        if float(np.max(np.abs(s))) < 1e-5:
            converged = True
            break
        sy = float(s @ y)  # Barzilai-Borwein step for the next iteration
        step = float(s @ s) / sy if sy > 1e-12 else 2.0 * step
    return rollout(x0, u, still, p), u, iteration, converged, value
