from __future__ import annotations

from dataclasses import dataclass
import time

import numpy as np

from rid_localization.differential_game.game_model import (
    GameParameters,
    clip_observer_control,
    clip_spoofer_control,
    doppler_measurement,
    initial_joint_state,
    instantaneous_fim,
    step_dynamics,
)

from rid_localization.differential_game.ilq_zero_sum import (
    solve_observer_best_response,
    solve_spoofer_best_response,
    solve_zero_sum_game,
)

from rid_localization.differential_game.ukf_doppler import (
    UKFParameters,
    initialize_ukf,
    ukf_step,
)


# =============================================================================
# CONFIGURATION
# =============================================================================

@dataclass
class ClosedLoopSuiteConfig:

    mission_s: float = 60.0

    dt: float = 0.5

    replan_s: float = 2.0

    game_horizon_s: float = 8.0

    game_max_iterations: int = 18

    game_step_size: float = 0.15

    game_tolerance: float = 1.0e-3

    random_seed: int = 42

    measurement_noise_seed: int = 2026

    initial_position_offset_m: tuple = (
        80.0,
        -60.0,
        40.0,
    )

    # Smooth random-control persistence.
    random_control_hold_s: float = 2.0

    # Regularization for information metrics.
    fim_epsilon: float = 1.0e-6

    covariance_epsilon: float = 1.0e-9


# =============================================================================
# UTILITIES
# =============================================================================

def _num_steps(duration, dt):

    return int(
        round(
            duration / dt
        )
    )


def _decompose_joint_state(state):

    state = np.asarray(
        state,
        dtype=float,
    )

    if state.shape != (24,):

        raise ValueError(
            f"Expected joint state (24,), got {state.shape}"
        )

    observer_positions = np.zeros(
        (3, 3),
        dtype=float,
    )

    observer_velocities = np.zeros(
        (3, 3),
        dtype=float,
    )

    for i in range(3):

        base = 6 * i

        observer_positions[i] = (
            state[
                base:
                base + 3
            ]
        )

        observer_velocities[i] = (
            state[
                base + 3:
                base + 6
            ]
        )

    spoofer_state = (
        state[
            18:24
        ].copy()
    )

    return (
        observer_positions,
        observer_velocities,
        spoofer_state,
    )


def _planning_state(
    true_state,
    estimated_spoofer_state,
):

    x = np.asarray(
        true_state,
        dtype=float,
    ).copy()

    x[
        18:24
    ] = (
        estimated_spoofer_state
    )

    return x


# =============================================================================
# CONTROL SEQUENCES
# =============================================================================

def _zero_controls(
    horizon_steps,
):

    return (
        np.zeros(
            (
                horizon_steps,
                9,
            ),
            dtype=float,
        ),
        np.zeros(
            (
                horizon_steps,
                3,
            ),
            dtype=float,
        ),
    )


def _normalize_solver_controls(result):

    if isinstance(result, dict):

        Uo = np.asarray(
            result[
                "observer_controls"
            ],
            dtype=float,
        )

        Us = np.asarray(
            result[
                "spoofer_controls"
            ],
            dtype=float,
        )

        converged = bool(
            result.get(
                "converged",
                False,
            )
        )

        iterations = float(
            result.get(
                "iterations",
                0,
            )
        )

    else:

        Uo = np.asarray(
            result.observer_controls,
            dtype=float,
        )

        Us = np.asarray(
            result.spoofer_controls,
            dtype=float,
        )

        converged = bool(
            getattr(
                result,
                "converged",
                False,
            )
        )

        iterations = float(
            getattr(
                result,
                "iterations",
                0,
            )
        )

    if Uo.ndim == 3:

        Uo = Uo.reshape(
            Uo.shape[0],
            9,
        )

    if (
        Uo.ndim != 2
        or Uo.shape[1] != 9
    ):

        raise ValueError(
            f"Unexpected observer control shape {Uo.shape}"
        )

    if (
        Us.ndim != 2
        or Us.shape[1] != 3
    ):

        raise ValueError(
            f"Unexpected spoofer control shape {Us.shape}"
        )

    return (
        Uo,
        Us,
        converged,
        iterations,
    )


def _shift_controls(U):

    shifted = np.zeros_like(
        U
    )

    if len(U) == 0:

        return shifted

    if len(U) == 1:

        shifted[0] = U[0]

        return shifted

    shifted[:-1] = U[1:]

    shifted[-1] = U[-1]

    return shifted


# =============================================================================
# RANDOM CONTROLS
# =============================================================================

def _random_observer_control(
    rng,
    parameters,
):

    raw = rng.normal(
        size=9
    )

    raw = (
        0.6
        * raw
    )

    return np.asarray(
        clip_observer_control(
            raw,
            parameters,
        ),
        dtype=float,
    )


def _random_spoofer_control(
    rng,
    parameters,
):

    raw = (
        0.6
        * rng.normal(
            size=3
        )
    )

    return np.asarray(
        clip_spoofer_control(
            raw,
            parameters,
        ),
        dtype=float,
    )


# =============================================================================
# DOPPLER
# =============================================================================

def _true_doppler_vector(
    state,
    parameters,
):

    return np.asarray(
        [
            doppler_measurement(
                state,
                i,
                parameters,
            )
            for i in range(3)
        ],
        dtype=float,
    )


# =============================================================================
# INFORMATION METRICS
# =============================================================================

def _instantaneous_information(
    state,
    parameters,
    epsilon,
):

    J = np.asarray(
        instantaneous_fim(
            state,
            parameters,
        ),
        dtype=float,
    )

    J = (
        0.5
        * (
            J + J.T
        )
    )

    eigenvalues = np.linalg.eigvalsh(
        J
    )

    lambda_min = float(
        max(
            eigenvalues[0],
            0.0,
        )
    )

    sign, logdet = np.linalg.slogdet(
        J
        +
        epsilon
        * np.eye(
            J.shape[0]
        )
    )

    if sign <= 0:

        logdet = np.nan

    return (
        J,
        float(
            logdet
        ),
        lambda_min,
    )


def _posterior_information_metric(
    covariance,
    epsilon,
):

    covariance = (
        0.5
        *
        (
            covariance
            +
            covariance.T
        )
    )

    sign, logdet_P = (
        np.linalg.slogdet(
            covariance
            +
            epsilon
            * np.eye(6)
        )
    )

    if sign <= 0:

        return np.nan

    # Larger is better.
    return float(
        -logdet_P
    )


# =============================================================================
# SOLVER WRAPPERS
# =============================================================================

def _solve_observer_case(
    planning_state,
    warm_Uo,
    fixed_Us,
    parameters,
    config,
):

    result = (
        solve_observer_best_response(
            x0=planning_state,

            initial_observer_controls=warm_Uo,

            fixed_spoofer_controls=fixed_Us,

            parameters=parameters,

            max_iterations=(
                config.game_max_iterations
            ),

            step_size=(
                config.game_step_size
            ),

            tolerance=(
                config.game_tolerance
            ),
        )
    )

    return _normalize_solver_controls(
        result
    )


def _solve_spoofer_case(
    planning_state,
    fixed_Uo,
    warm_Us,
    parameters,
    config,
):

    result = (
        solve_spoofer_best_response(
            x0=planning_state,

            fixed_observer_controls=fixed_Uo,

            initial_spoofer_controls=warm_Us,

            parameters=parameters,

            max_iterations=(
                config.game_max_iterations
            ),

            step_size=(
                config.game_step_size
            ),

            tolerance=(
                config.game_tolerance
            ),
        )
    )

    return _normalize_solver_controls(
        result
    )


def _solve_zero_sum_case(
    planning_state,
    warm_Uo,
    warm_Us,
    parameters,
    config,
):

    result = (
        solve_zero_sum_game(
            x0=planning_state,

            initial_observer_controls=warm_Uo,

            initial_spoofer_controls=warm_Us,

            parameters=parameters,

            max_iterations=(
                config.game_max_iterations
            ),

            step_size=(
                config.game_step_size
            ),

            tolerance=(
                config.game_tolerance
            ),
        )
    )

    return _normalize_solver_controls(
        result
    )


# =============================================================================
# RUN ONE CASE
# =============================================================================

def run_closed_loop_case(
    case_name,
    game_parameters: GameParameters,
    ukf_parameters: UKFParameters,
    config: ClosedLoopSuiteConfig,
):

    valid_cases = {
        "random_random",
        "optimal_observers",
        "optimal_spoofer",
        "zero_sum",
    }

    if case_name not in valid_cases:

        raise ValueError(
            f"Unknown case {case_name}"
        )

    dt = float(
        config.dt
    )

    mission_steps = (
        _num_steps(
            config.mission_s,
            dt,
        )
    )

    horizon_steps = max(
        2,
        _num_steps(
            config.game_horizon_s,
            dt,
        ),
    )

    replan_steps = max(
        1,
        _num_steps(
            config.replan_s,
            dt,
        ),
    )

    random_hold_steps = max(
        1,
        _num_steps(
            config.random_control_hold_s,
            dt,
        ),
    )

    t = (
        np.arange(
            mission_steps + 1
        )
        * dt
    )

    # -----------------------------------------------------------------
    # TRUE state
    # -----------------------------------------------------------------

    true_state = np.asarray(
        initial_joint_state(),
        dtype=float,
    )

    (
        initial_observer_positions,
        _,
        _,
    ) = _decompose_joint_state(
        true_state
    )

    # -----------------------------------------------------------------
    # UKF
    # -----------------------------------------------------------------

    initial_estimate = np.concatenate([
        np.mean(
            initial_observer_positions,
            axis=0,
        )
        +
        np.asarray(
            config.initial_position_offset_m,
            dtype=float,
        ),

        np.zeros(3),
    ])

    ukf_state = (
        initialize_ukf(
            initial_estimate,
            ukf_parameters,
        )
    )

    # -----------------------------------------------------------------
    # Random generators
    #
    # Separate seeds allow repeatability.
    # -----------------------------------------------------------------

    rng_observer = (
        np.random.default_rng(
            config.random_seed
            + 101
        )
    )

    rng_spoofer = (
        np.random.default_rng(
            config.random_seed
            + 202
        )
    )

    rng_measurement = (
        np.random.default_rng(
            config.measurement_noise_seed
        )
    )

    # -----------------------------------------------------------------
    # Initial controls
    # -----------------------------------------------------------------

    (
        warm_Uo,
        warm_Us,
    ) = _zero_controls(
        horizon_steps
    )

    active_Uo = (
        warm_Uo.copy()
    )

    active_Us = (
        warm_Us.copy()
    )

    active_index = 0

    random_Uo = np.zeros(
        9
    )

    random_Us = np.zeros(
        3
    )

    # -----------------------------------------------------------------
    # Histories
    # -----------------------------------------------------------------

    true_states = np.zeros(
        (
            mission_steps + 1,
            24,
        )
    )

    estimated_spoofer_states = np.zeros(
        (
            mission_steps + 1,
            6,
        )
    )

    covariance_history = np.zeros(
        (
            mission_steps + 1,
            6,
            6,
        )
    )

    observer_controls = np.zeros(
        (
            mission_steps,
            9,
        )
    )

    spoofer_controls = np.zeros(
        (
            mission_steps,
            3,
        )
    )

    true_doppler = np.zeros(
        (
            mission_steps,
            3,
        )
    )

    measured_doppler = np.zeros(
        (
            mission_steps,
            3,
        )
    )

    nis = np.full(
        mission_steps,
        np.nan,
    )

    accepted = np.zeros(
        mission_steps,
        dtype=bool,
    )

    innovation_rmse = np.full(
        mission_steps,
        np.nan,
    )

    solver_time = np.zeros(
        mission_steps
    )

    solver_iterations = np.zeros(
        mission_steps
    )

    solver_converged = np.zeros(
        mission_steps,
        dtype=bool,
    )

    fim_logdet_instantaneous = np.full(
        mission_steps + 1,
        np.nan,
    )

    fim_lambda_min = np.full(
        mission_steps + 1,
        np.nan,
    )

    fim_logdet_accumulated = np.full(
        mission_steps + 1,
        np.nan,
    )

    posterior_information = np.full(
        mission_steps + 1,
        np.nan,
    )

    # -----------------------------------------------------------------

    true_states[0] = (
        true_state
    )

    estimated_spoofer_states[0] = (
        ukf_state.mean
    )

    covariance_history[0] = (
        ukf_state.covariance
    )

    # -----------------------------------------------------------------
    # Initial information
    # -----------------------------------------------------------------

    (
        J0,
        fim_logdet_instantaneous[0],
        fim_lambda_min[0],
    ) = _instantaneous_information(
        true_state,
        game_parameters,
        config.fim_epsilon,
    )

    J_accumulated = (
        J0.copy()
    )

    sign, value = np.linalg.slogdet(
        J_accumulated
        +
        config.fim_epsilon
        * np.eye(6)
    )

    if sign > 0:

        fim_logdet_accumulated[0] = (
            value
        )

    posterior_information[0] = (
        _posterior_information_metric(
            ukf_state.covariance,
            config.covariance_epsilon,
        )
    )

    last_converged = False
    last_iterations = 0

    # =================================================================
    # MISSION LOOP
    # =================================================================

    for k in range(
        mission_steps
    ):

        planning_state = (
            _planning_state(
                true_state,
                ukf_state.mean,
            )
        )

        # =============================================================
        # RANDOM CONTROL REFRESH
        # =============================================================

        if (
            k
            %
            random_hold_steps
            ==
            0
        ):

            random_Uo = (
                _random_observer_control(
                    rng_observer,
                    game_parameters,
                )
            )

            random_Us = (
                _random_spoofer_control(
                    rng_spoofer,
                    game_parameters,
                )
            )

        # =============================================================
        # REPLAN
        # =============================================================

        should_replan = (
            k % replan_steps == 0
        )

        solve_elapsed = 0.0

        if should_replan:

            solve_start = (
                time.perf_counter()
            )

            if (
                case_name
                ==
                "random_random"
            ):

                active_Uo = np.tile(
                    random_Uo,
                    (
                        horizon_steps,
                        1,
                    ),
                )

                active_Us = np.tile(
                    random_Us,
                    (
                        horizon_steps,
                        1,
                    ),
                )

                last_converged = True

                last_iterations = 0

            elif (
                case_name
                ==
                "optimal_observers"
            ):

                fixed_Us = np.tile(
                    random_Us,
                    (
                        horizon_steps,
                        1,
                    ),
                )

                (
                    active_Uo,
                    active_Us,
                    last_converged,
                    last_iterations,
                ) = _solve_observer_case(
                    planning_state,
                    warm_Uo,
                    fixed_Us,
                    game_parameters,
                    config,
                )

            elif (
                case_name
                ==
                "optimal_spoofer"
            ):

                fixed_Uo = np.tile(
                    random_Uo,
                    (
                        horizon_steps,
                        1,
                    ),
                )

                (
                    active_Uo,
                    active_Us,
                    last_converged,
                    last_iterations,
                ) = _solve_spoofer_case(
                    planning_state,
                    fixed_Uo,
                    warm_Us,
                    game_parameters,
                    config,
                )

            elif (
                case_name
                ==
                "zero_sum"
            ):

                (
                    active_Uo,
                    active_Us,
                    last_converged,
                    last_iterations,
                ) = _solve_zero_sum_case(
                    planning_state,
                    warm_Uo,
                    warm_Us,
                    game_parameters,
                    config,
                )

            solve_elapsed = (
                time.perf_counter()
                -
                solve_start
            )

            warm_Uo = (
                _shift_controls(
                    active_Uo
                )
            )

            warm_Us = (
                _shift_controls(
                    active_Us
                )
            )

            active_index = 0

        # =============================================================
        # CONTROL SELECTION
        # =============================================================

        if (
            active_index
            >=
            len(
                active_Uo
            )
        ):

            active_index = (
                len(
                    active_Uo
                )
                -
                1
            )

        uo = np.asarray(
            active_Uo[
                active_index
            ],
            dtype=float,
        )

        us = np.asarray(
            active_Us[
                active_index
            ],
            dtype=float,
        )

        uo = np.asarray(
            clip_observer_control(
                uo,
                game_parameters,
            ),
            dtype=float,
        )

        us = np.asarray(
            clip_spoofer_control(
                us,
                game_parameters,
            ),
            dtype=float,
        )

        observer_controls[k] = (
            uo
        )

        spoofer_controls[k] = (
            us
        )

        solver_time[k] = (
            solve_elapsed
        )

        solver_iterations[k] = (
            last_iterations
        )

        solver_converged[k] = (
            last_converged
        )

        # =============================================================
        # TRUE DYNAMICS
        # =============================================================

        true_state = np.asarray(
            step_dynamics(
                true_state,
                uo,
                us,
                game_parameters,
            ),
            dtype=float,
        )

        true_states[
            k + 1
        ] = (
            true_state
        )

        # =============================================================
        # DOPPLER
        # =============================================================

        z_true = (
            _true_doppler_vector(
                true_state,
                game_parameters,
            )
        )

        z_noise = (
            ukf_parameters.doppler_noise_std_hz
            *
            rng_measurement.normal(
                size=3
            )
        )

        z_measured = (
            z_true
            +
            z_noise
        )

        true_doppler[k] = (
            z_true
        )

        measured_doppler[k] = (
            z_measured
        )

        # =============================================================
        # UKF
        # =============================================================

        (
            observer_positions,
            observer_velocities,
            _,
        ) = _decompose_joint_state(
            true_state
        )

        update = (
            ukf_step(
                state=ukf_state,

                measurement=z_measured,

                observer_positions=(
                    observer_positions
                ),

                observer_velocities=(
                    observer_velocities
                ),

                dt=dt,

                parameters=(
                    ukf_parameters
                ),
            )
        )

        ukf_state = (
            update.state
        )

        estimated_spoofer_states[
            k + 1
        ] = (
            ukf_state.mean
        )

        covariance_history[
            k + 1
        ] = (
            ukf_state.covariance
        )

        nis[k] = (
            update.nis
        )

        accepted[k] = (
            update.accepted
        )

        innovation_rmse[k] = (
            update.innovation_rmse_hz
        )

        # =============================================================
        # INFORMATION METRICS
        # =============================================================

        (
            J,
            fim_logdet_instantaneous[
                k + 1
            ],
            fim_lambda_min[
                k + 1
            ],
        ) = _instantaneous_information(
            true_state,
            game_parameters,
            config.fim_epsilon,
        )

        J_accumulated += (
            J
        )

        sign, value = (
            np.linalg.slogdet(
                J_accumulated
                +
                config.fim_epsilon
                * np.eye(6)
            )
        )

        if sign > 0:

            fim_logdet_accumulated[
                k + 1
            ] = (
                value
            )

        posterior_information[
            k + 1
        ] = (
            _posterior_information_metric(
                ukf_state.covariance,
                config.covariance_epsilon,
            )
        )

        active_index += 1

    # =================================================================
    # POSTPROCESS
    # =================================================================

    true_spoofer = (
        true_states[
            :,
            18:24,
        ]
    )

    state_error = (
        estimated_spoofer_states
        -
        true_spoofer
    )

    position_error = np.linalg.norm(
        state_error[
            :,
            :3,
        ],
        axis=1,
    )

    horizontal_error = np.linalg.norm(
        state_error[
            :,
            :2,
        ],
        axis=1,
    )

    vertical_error = np.abs(
        state_error[
            :,
            2,
        ]
    )

    velocity_error = np.linalg.norm(
        state_error[
            :,
            3:,
        ],
        axis=1,
    )

    position_uncertainty = np.sqrt(
        np.trace(
            covariance_history[
                :,
                :3,
                :3,
            ],
            axis1=1,
            axis2=2,
        )
    )

    # -----------------------------------------------------------------
    # Observer positions for plotting / animation
    # -----------------------------------------------------------------

    observer_positions_history = np.zeros(
        (
            mission_steps + 1,
            3,
            3,
        )
    )

    observer_velocities_history = np.zeros(
        (
            mission_steps + 1,
            3,
            3,
        )
    )

    for k in range(
        mission_steps + 1
    ):

        (
            observer_positions_history[k],
            observer_velocities_history[k],
            _,
        ) = _decompose_joint_state(
            true_states[k]
        )

    return {
        "case_name":
            np.asarray(
                case_name
            ),

        "time":
            t,

        "true_states":
            true_states,

        "observer_positions":
            observer_positions_history,

        "observer_velocities":
            observer_velocities_history,

        "true_spoofer_states":
            true_spoofer,

        "estimated_spoofer_states":
            estimated_spoofer_states,

        "covariance":
            covariance_history,

        "position_uncertainty_m":
            position_uncertainty,

        "observer_controls":
            observer_controls,

        "spoofer_controls":
            spoofer_controls,

        "true_doppler_hz":
            true_doppler,

        "measured_doppler_hz":
            measured_doppler,

        "nis":
            nis,

        "update_accepted":
            accepted,

        "innovation_rmse_hz":
            innovation_rmse,

        "solver_time_s":
            solver_time,

        "solver_iterations":
            solver_iterations,

        "solver_converged":
            solver_converged,

        "fim_logdet_instantaneous":
            fim_logdet_instantaneous,

        "fim_lambda_min":
            fim_lambda_min,

        "fim_logdet_accumulated":
            fim_logdet_accumulated,

        "posterior_information":
            posterior_information,

        "position_error_m":
            position_error,

        "horizontal_error_m":
            horizontal_error,

        "vertical_error_m":
            vertical_error,

        "velocity_error_mps":
            velocity_error,
    }