from __future__ import annotations

from dataclasses import dataclass
import time
import numpy as np
from scipy.optimize import least_squares

from .game_model import (
    GameParameters,
    accumulated_information_history,
    control_effort,
    doppler_measurement,
    initial_joint_state,
    minimum_observer_spoofer_range,
    rollout_joint_dynamics,
    split_joint_state,
)
from .ilq_zero_sum import (
    solve_observer_best_response,
    solve_spoofer_best_response,
    solve_zero_sum_game,
)


@dataclass
class ExperimentConfig:
    mission_s: float = 60.0
    dt: float = 0.5
    observer_accel_max: float = 2.0
    spoofer_accel_max: float = 2.0
    observer_speed_max: float = 15.0
    spoofer_speed_max: float = 15.0
    gamma_observer: float = 2.0e-3
    gamma_spoofer: float = 2.0e-3
    game_max_iter: int = 18
    game_step_size: float = 0.15
    game_tol: float = 1.0e-3
    carrier_frequency_hz: float = 2.437e9
    doppler_noise_std_hz: float = 1.0
    fim_regularization: float = 1.0e-6
    random_seed: int = 42
    measurement_noise_seed: int = 2026
    random_control_hold_s: float = 2.0
    random_control_fraction: float = 0.45
    localization_window_s: float = 8.0
    localization_min_samples: int = 8
    estimator_max_nfev: int = 300


def _params(c: ExperimentConfig) -> GameParameters:
    return GameParameters(
        dt=c.dt,
        carrier_frequency_hz=c.carrier_frequency_hz,
        doppler_noise_std_hz=c.doppler_noise_std_hz,
        fim_regularization=c.fim_regularization,
        observer_accel_max=c.observer_accel_max,
        spoofer_accel_max=c.spoofer_accel_max,
        observer_speed_max=c.observer_speed_max,
        spoofer_speed_max=c.spoofer_speed_max,
        gamma_observer=c.gamma_observer,
        gamma_spoofer=c.gamma_spoofer,
    )


def _random_controls(c, N, rng_o, rng_s):
    Uo = np.zeros((N, 3, 3), dtype=float)
    Us = np.zeros((N, 3), dtype=float)
    hold = max(1, int(round(c.random_control_hold_s / c.dt)))
    for start in range(0, N, hold):
        end = min(N, start + hold)
        for i in range(3):
            d = rng_o.normal(size=3)
            d /= max(np.linalg.norm(d), 1e-12)
            Uo[start:end, i] = (
                d * c.random_control_fraction * c.observer_accel_max
                * rng_o.uniform(0.25, 1.0)
            )
        d = rng_s.normal(size=3)
        d /= max(np.linalg.norm(d), 1e-12)
        Us[start:end] = (
            d * c.random_control_fraction * c.spoofer_accel_max
            * rng_s.uniform(0.25, 1.0)
        )
    return Uo, Us


def _decompose(X):
    op = np.zeros((len(X), 3, 3), dtype=float)
    ov = np.zeros_like(op)
    sp = np.zeros((len(X), 3), dtype=float)
    sv = np.zeros_like(sp)
    for k, x in enumerate(X):
        op[k], ov[k], sp[k], sv[k] = split_joint_state(x)
    return op, ov, sp, sv


def _measurement_noise(config: ExperimentConfig, n_times: int) -> np.ndarray:
    # Identical normalized noise realization for every case.
    rng = np.random.default_rng(config.measurement_noise_seed)
    return rng.normal(size=(n_times, 3))


def _noisy_doppler_history(X, parameters, config):
    eps = _measurement_noise(config, len(X))
    truth = np.zeros((len(X), 3), dtype=float)
    for k, x in enumerate(X):
        for i in range(3):
            truth[k, i] = doppler_measurement(x, i, parameters)
    measured = truth + config.doppler_noise_std_hz * eps
    return truth, measured, eps


def _doppler_from_local_target_state(position, velocity, obs_position, obs_velocity, wavelength):
    r = position - obs_position
    rho = max(float(np.linalg.norm(r)), 1.0e-8)
    e = r / rho
    return float(-(1.0 / wavelength) * np.dot(velocity - obs_velocity, e))


def _estimate_spoofer_trajectory(time_vector, observer_positions, observer_velocities,
                                 measured_doppler, config, parameters):
    """
    Sliding-window nonlinear least-squares Doppler estimator.

    At each time k the unknown six-state vector is the spoofer state at t_k:
        theta = [p_s(t_k), v_s(t_k)].
    Within the window a constant-velocity model is used:
        p_s(t_j) = p_s(t_k) - v_s(t_k) * (t_k - t_j).

    The true spoofer state is never used as an initial guess.
    """
    n = len(time_vector)
    est_p = np.full((n, 3), np.nan, dtype=float)
    est_v = np.full((n, 3), np.nan, dtype=float)
    valid = np.zeros(n, dtype=bool)
    residual_rmse = np.full(n, np.nan, dtype=float)
    condition_number = np.full(n, np.nan, dtype=float)

    window_steps = max(1, int(round(config.localization_window_s / config.dt)))
    min_samples = max(2, int(config.localization_min_samples))
    previous = None

    for k in range(n):
        start = max(0, k - window_steps + 1)
        idx = np.arange(start, k + 1)
        if idx.size < min_samples:
            continue

        tk = time_vector[k]

        if previous is None:
            # Geometry-only initialization: center of current observer triangle,
            # slightly below its mean altitude; velocity from observer mean.
            p0 = np.mean(observer_positions[k], axis=0)
            p0[2] = max(10.0, p0[2] - 40.0)
            v0 = np.mean(observer_velocities[k], axis=0)
            theta0 = np.concatenate([p0, v0])
        else:
            dt_since = time_vector[k] - time_vector[k - 1]
            theta0 = previous.copy()
            theta0[:3] = theta0[:3] + theta0[3:] * dt_since

        def residual(theta):
            pk = theta[:3]
            vk = theta[3:]
            values = []
            for j in idx:
                dt_back = tk - time_vector[j]
                pj = pk - vk * dt_back
                for i in range(3):
                    pred = _doppler_from_local_target_state(
                        pj, vk,
                        observer_positions[j, i],
                        observer_velocities[j, i],
                        parameters.wavelength_m,
                    )
                    values.append((pred - measured_doppler[j, i]) / max(config.doppler_noise_std_hz, 1e-9))
            return np.asarray(values, dtype=float)

        # Broad physical bounds prevent absurd local minima without using truth.
        lower = np.array([-5000.0, -5000.0, 0.0, -80.0, -80.0, -40.0])
        upper = np.array([ 5000.0,  5000.0, 2000.0, 80.0, 80.0, 40.0])
        theta0 = np.minimum(np.maximum(theta0, lower + 1e-6), upper - 1e-6)

        try:
            sol = least_squares(
                residual,
                theta0,
                bounds=(lower, upper),
                method="trf",
                loss="soft_l1",
                f_scale=1.0,
                max_nfev=config.estimator_max_nfev,
                x_scale="jac",
            )
        except Exception:
            continue

        if not sol.success or not np.all(np.isfinite(sol.x)):
            continue

        r = residual(sol.x)
        est_p[k] = sol.x[:3]
        est_v[k] = sol.x[3:]
        valid[k] = True
        residual_rmse[k] = float(np.sqrt(np.mean(r * r)) * config.doppler_noise_std_hz)
        previous = sol.x.copy()

        try:
            svals = np.linalg.svd(sol.jac, compute_uv=False)
            if svals.size and svals[-1] > 1e-12:
                condition_number[k] = float(svals[0] / svals[-1])
        except np.linalg.LinAlgError:
            pass

    return {
        "spoofer_position_estimate": est_p,
        "spoofer_velocity_estimate": est_v,
        "estimation_valid": valid,
        "estimator_residual_rmse_hz": residual_rmse,
        "estimator_condition_number": condition_number,
    }


def _error_histories(true_p, true_v, estimate):
    ep = estimate["spoofer_position_estimate"]
    ev = estimate["spoofer_velocity_estimate"]
    valid = estimate["estimation_valid"].copy()
    valid &= np.all(np.isfinite(ep), axis=1) & np.all(np.isfinite(ev), axis=1)

    e3 = np.full(len(true_p), np.nan)
    eh = np.full(len(true_p), np.nan)
    ez = np.full(len(true_p), np.nan)
    e_vel = np.full(len(true_p), np.nan)
    if np.any(valid):
        dp = ep[valid] - true_p[valid]
        dv = ev[valid] - true_v[valid]
        e3[valid] = np.linalg.norm(dp, axis=1)
        eh[valid] = np.linalg.norm(dp[:, :2], axis=1)
        ez[valid] = np.abs(dp[:, 2])
        e_vel[valid] = np.linalg.norm(dv, axis=1)

    return {
        "position_error_m": e3,
        "horizontal_error_m": eh,
        "vertical_error_m": ez,
        "velocity_error_mps": e_vel,
        "estimation_valid": valid,
    }


def _safe_rmse(values):
    values = np.asarray(values, dtype=float)
    finite = values[np.isfinite(values)]
    return float(np.sqrt(np.mean(finite * finite))) if finite.size else np.nan


def _safe_percentile(values, q):
    values = np.asarray(values, dtype=float)
    finite = values[np.isfinite(values)]
    return float(np.percentile(finite, q)) if finite.size else np.nan


def run_case(case_name, observer_mode, spoofer_mode, config, random_seed=None):
    seed = config.random_seed if random_seed is None else int(random_seed)
    rng_o = np.random.default_rng(seed)
    rng_s = np.random.default_rng(seed + 10000)
    p = _params(config)
    x0 = initial_joint_state()
    N = int(round(config.mission_s / config.dt))
    t = np.arange(N + 1, dtype=float) * config.dt
    Uo0, Us0 = _random_controls(config, N, rng_o, rng_s)

    start = time.perf_counter()
    if observer_mode == "random" and spoofer_mode == "random":
        X = rollout_joint_dynamics(x0, Uo0, Us0, p)
        Uo, Us = Uo0, Us0
        iterations = 0
        objhist = np.empty(0)
        uphist = np.empty(0)
        converged = True
    elif observer_mode == "optimal" and spoofer_mode == "random":
        r = solve_observer_best_response(x0, Uo0, Us0, p, config.game_max_iter, config.game_step_size, config.game_tol)
        X, Uo, Us, iterations = r.states, r.observer_controls, r.spoofer_controls, r.iterations
        objhist, uphist, converged = r.objective_history, r.max_update_history, r.converged
    elif observer_mode == "random" and spoofer_mode == "optimal":
        r = solve_spoofer_best_response(x0, Uo0, Us0, p, config.game_max_iter, config.game_step_size, config.game_tol)
        X, Uo, Us, iterations = r.states, r.observer_controls, r.spoofer_controls, r.iterations
        objhist, uphist, converged = r.objective_history, r.max_update_history, r.converged
    elif observer_mode == "optimal" and spoofer_mode == "optimal":
        r = solve_zero_sum_game(x0, Uo0, Us0, p, config.game_max_iter, config.game_step_size, config.game_tol)
        X, Uo, Us, iterations = r.states, r.observer_controls, r.spoofer_controls, r.iterations
        objhist, uphist, converged = r.objective_history, r.max_update_history, r.converged
    else:
        raise ValueError("Modes must each be 'random' or 'optimal'")
    solve_time = time.perf_counter() - start

    info = accumulated_information_history(X, p)
    op, ov, sp, sv = _decompose(X)
    doppler_true, doppler_measured, normalized_noise = _noisy_doppler_history(X, p, config)
    estimate = _estimate_spoofer_trajectory(t, op, ov, doppler_measured, config, p)
    errors = _error_histories(sp, sv, estimate)
    valid = errors["estimation_valid"]

    result = {
        "case": case_name,
        "time": t,
        "states": X,
        "observer_positions": op,
        "observer_velocities": ov,
        "spoofer_positions": sp,
        "spoofer_velocities": sv,
        "observer_controls": Uo,
        "spoofer_controls": Us,
        "doppler_true_hz": doppler_true,
        "doppler_measured_hz": doppler_measured,
        "normalized_measurement_noise": normalized_noise,
        "accumulated_logdet": info["logdet"],
        "lambda_min": info["lambda_min"],
        "instantaneous_logdet": info["instantaneous_logdet"],
        "fim_history": info["fim_history"],
        "observer_effort": control_effort(Uo, config.dt),
        "spoofer_effort": control_effort(Us, config.dt),
        "min_range_m": minimum_observer_spoofer_range(X),
        "iterations": float(iterations),
        "converged": bool(converged),
        "solve_time_s": float(solve_time),
        "objective_history": objhist,
        "max_update_history": uphist,
        "position_rmse_m": _safe_rmse(errors["position_error_m"]),
        "horizontal_rmse_m": _safe_rmse(errors["horizontal_error_m"]),
        "vertical_rmse_m": _safe_rmse(errors["vertical_error_m"]),
        "velocity_rmse_mps": _safe_rmse(errors["velocity_error_mps"]),
        "p95_position_error_m": _safe_percentile(errors["position_error_m"], 95.0),
        "availability": float(np.mean(valid)),
    }
    result.update(estimate)
    result.update(errors)
    return result
