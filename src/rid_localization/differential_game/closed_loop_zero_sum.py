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
    step_dynamics,
)

from rid_localization.differential_game.ilq_zero_sum import (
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
class ClosedLoopConfig:

    # Total physical experiment duration.
    mission_s: float = 60.0

    # Physical simulation / measurement interval.
    dt: float = 0.5

    # Re-solve the differential game every this many seconds.
    replan_s: float = 2.0

    # Prediction horizon used by the zero-sum game.
    game_horizon_s: float = 8.0

    # iLQ game solver settings.
    game_max_iterations: int = 18

    game_step_size: float = 0.15

    game_tolerance: float = 1.0e-3

    # Seeds.
    random_seed: int = 42

    measurement_noise_seed: int = 2026

    # Truth-independent initial UKF mean.
    #
    # We initialize the estimated target position relative to the
    # observer centroid rather than using the true spoofer position.
    initial_position_offset_m: tuple = (
        80.0,
        -60.0,
        40.0,
    )


# =============================================================================
# SMALL UTILITIES
# =============================================================================

def _num_steps(
    duration: float,
    dt: float,
) -> int:

    return int(
        round(
            duration / dt
        )
    )


# =============================================================================
# JOINT STATE DECOMPOSITION
# =============================================================================

def _decompose_joint_state(
    state: np.ndarray,
):
    """
    Joint state convention:

        observer 1:
            x[0:6]

        observer 2:
            x[6:12]

        observer 3:
            x[12:18]

        spoofer:
            x[18:24]

    Each 6-state block is assumed to be

        [px, py, pz, vx, vy, vz].
    """

    state = np.asarray(
        state,
        dtype=float,
    )

    if state.size != 24:

        raise ValueError(
            "Expected 24-dimensional joint state, "
            f"but received shape {state.shape}."
        )

    observer_positions = np.zeros(
        (
            3,
            3,
        ),
        dtype=float,
    )

    observer_velocities = np.zeros(
        (
            3,
            3,
        ),
        dtype=float,
    )

    for observer_index in range(3):

        base = (
            6
            * observer_index
        )

        observer_positions[
            observer_index
        ] = state[
            base:
            base + 3
        ]

        observer_velocities[
            observer_index
        ] = state[
            base + 3:
            base + 6
        ]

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


# =============================================================================
# PLANNING STATE
# =============================================================================

def _planning_joint_state(
    true_joint_state: np.ndarray,
    estimated_spoofer_state: np.ndarray,
):
    """
    Construct the state seen by the trajectory planner.

    Observer states:
        Known exactly from onboard navigation in this experiment.

    Spoofer state:
        Replaced by the UKF estimate.

    This prevents the observer-side planner from using the true spoofer
    state, which would be unavailable in a real localization problem.
    """

    planning_state = np.asarray(
        true_joint_state,
        dtype=float,
    ).copy()

    estimated_spoofer_state = np.asarray(
        estimated_spoofer_state,
        dtype=float,
    )

    if estimated_spoofer_state.shape != (6,):

        raise ValueError(
            "Expected UKF spoofer state with shape (6,), "
            f"received {estimated_spoofer_state.shape}."
        )

    planning_state[
        18:24
    ] = estimated_spoofer_state

    return planning_state


# =============================================================================
# CONTROL REPRESENTATION
# =============================================================================

def _initial_control_sequences(
    horizon_steps: int,
):
    """
    IMPORTANT:

    The existing game model represents all three observer controls as
    one flattened joint control vector:

        u_o =
        [
            u_1x, u_1y, u_1z,
            u_2x, u_2y, u_2z,
            u_3x, u_3y, u_3z
        ]

    Therefore

        u_o in R^9

    and the complete horizon has shape

        (N, 9).

    The spoofer has one 3-D control:

        u_s in R^3

    giving shape

        (N, 3).
    """

    observer_controls = np.zeros(
        (
            horizon_steps,
            9,
        ),
        dtype=float,
    )

    spoofer_controls = np.zeros(
        (
            horizon_steps,
            3,
        ),
        dtype=float,
    )

    return (
        observer_controls,
        spoofer_controls,
    )


# =============================================================================
# NORMALIZE SOLVER OUTPUT
# =============================================================================

def _extract_solver_controls(
    result,
):
    """
    Extract controls from SolverResult and standardize their shape.

    Output
    ------
    observer_controls:
        shape (N, 9)

    spoofer_controls:
        shape (N, 3)
    """

    # -----------------------------------------------------------------
    # Support either a dataclass/object result or dictionary result.
    # -----------------------------------------------------------------

    if isinstance(
        result,
        dict,
    ):

        observer_controls = np.asarray(
            result[
                "observer_controls"
            ],
            dtype=float,
        )

        spoofer_controls = np.asarray(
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

        observer_controls = np.asarray(
            result.observer_controls,
            dtype=float,
        )

        spoofer_controls = np.asarray(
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

    # -----------------------------------------------------------------
    # Observer controls
    # -----------------------------------------------------------------

    # Some versions may return:
    #
    #     (N, 3, 3)
    #
    # Convert to the game model's native:
    #
    #     (N, 9)
    #
    if observer_controls.ndim == 3:

        if (
            observer_controls.shape[1:]
            !=
            (3, 3)
        ):

            raise ValueError(
                "Unexpected observer-control shape "
                f"{observer_controls.shape}. "
                "Expected (N,3,3) or (N,9)."
            )

        observer_controls = (
            observer_controls.reshape(
                observer_controls.shape[0],
                9,
            )
        )

    elif observer_controls.ndim == 2:

        if (
            observer_controls.shape[1]
            !=
            9
        ):

            raise ValueError(
                "Unexpected observer-control shape "
                f"{observer_controls.shape}. "
                "Expected second dimension to equal 9."
            )

    else:

        raise ValueError(
            "Unexpected observer-control shape "
            f"{observer_controls.shape}."
        )

    # -----------------------------------------------------------------
    # Spoofer controls
    # -----------------------------------------------------------------

    if (
        spoofer_controls.ndim
        !=
        2
        or
        spoofer_controls.shape[1]
        !=
        3
    ):

        raise ValueError(
            "Unexpected spoofer-control shape "
            f"{spoofer_controls.shape}. "
            "Expected (N,3)."
        )

    return (
        observer_controls,
        spoofer_controls,
        converged,
        iterations,
    )


# =============================================================================
# WARM START
# =============================================================================

def _shift_warm_start(
    controls: np.ndarray,
):
    """
    Shift previous optimal sequence forward one step.

    Example:

        [u0, u1, u2, u3]

    becomes

        [u1, u2, u3, u3]

    for the next optimization.
    """

    controls = np.asarray(
        controls,
        dtype=float,
    )

    shifted = np.zeros_like(
        controls
    )

    if len(
        controls
    ) == 0:

        return shifted

    if len(
        controls
    ) == 1:

        shifted[0] = (
            controls[0]
        )

        return shifted

    shifted[:-1] = (
        controls[1:]
    )

    shifted[-1] = (
        controls[-1]
    )

    return shifted


# =============================================================================
# TRUE DOPPLER
# =============================================================================

def _true_doppler_vector(
    true_joint_state: np.ndarray,
    game_parameters: GameParameters,
):
    """
    Generate the noise-free simultaneous Doppler vector

        z_true =
        [z_1, z_2, z_3]^T.
    """

    return np.asarray(
        [
            doppler_measurement(
                true_joint_state,
                observer_index,
                game_parameters,
            )
            for observer_index in range(3)
        ],
        dtype=float,
    )


# =============================================================================
# CONTROL VALIDATION
# =============================================================================

def _validate_observer_control(
    control: np.ndarray,
):

    control = np.asarray(
        control,
        dtype=float,
    )

    if control.shape != (9,):

        raise ValueError(
            "Observer control must have shape (9,), "
            f"but received {control.shape}."
        )

    if not np.all(
        np.isfinite(
            control
        )
    ):

        raise ValueError(
            "Observer control contains non-finite values."
        )

    return control


def _validate_spoofer_control(
    control: np.ndarray,
):

    control = np.asarray(
        control,
        dtype=float,
    )

    if control.shape != (3,):

        raise ValueError(
            "Spoofer control must have shape (3,), "
            f"but received {control.shape}."
        )

    if not np.all(
        np.isfinite(
            control
        )
    ):

        raise ValueError(
            "Spoofer control contains non-finite values."
        )

    return control


# =============================================================================
# CLOSED-LOOP ZERO-SUM + UKF EXPERIMENT
# =============================================================================

def run_closed_loop_zero_sum(
    game_parameters: GameParameters,
    ukf_parameters: UKFParameters,
    config: ClosedLoopConfig,
):
    """
    Closed-loop experiment:

        UKF estimate
            ->
        zero-sum trajectory planner
            ->
        apply controls to true system
            ->
        receive 3 Doppler measurements
            ->
        UKF update
            ->
        repeat

    The trajectory planner never receives the true spoofer state.
    """

    # -----------------------------------------------------------------
    # Timing
    # -----------------------------------------------------------------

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

    time_vector = (
        np.arange(
            mission_steps + 1,
            dtype=float,
        )
        * dt
    )

    # -----------------------------------------------------------------
    # Initial TRUE physical state
    # -----------------------------------------------------------------

    true_state = np.asarray(
        initial_joint_state(),
        dtype=float,
    )

    if true_state.shape != (24,):

        raise ValueError(
            "initial_joint_state() must return shape (24,), "
            f"but returned {true_state.shape}."
        )

    (
        observer_positions_0,
        observer_velocities_0,
        true_spoofer_0,
    ) = _decompose_joint_state(
        true_state
    )

    # -----------------------------------------------------------------
    # Initial UKF belief
    #
    # IMPORTANT:
    # We do NOT initialize from true_spoofer_0.
    # -----------------------------------------------------------------

    observer_centroid = np.mean(
        observer_positions_0,
        axis=0,
    )

    initial_estimate = np.concatenate([
        observer_centroid
        +
        np.asarray(
            config.initial_position_offset_m,
            dtype=float,
        ),

        np.zeros(
            3,
            dtype=float,
        ),
    ])

    ukf_state = (
        initialize_ukf(
            initial_estimate,
            ukf_parameters,
        )
    )

    # -----------------------------------------------------------------
    # Initial game warm starts
    # -----------------------------------------------------------------

    (
        warm_observer_controls,
        warm_spoofer_controls,
    ) = _initial_control_sequences(
        horizon_steps
    )

    # -----------------------------------------------------------------
    # Measurement noise
    # -----------------------------------------------------------------

    noise_rng = (
        np.random.default_rng(
            config.measurement_noise_seed
        )
    )

    # -----------------------------------------------------------------
    # Histories
    # -----------------------------------------------------------------

    true_states = np.zeros(
        (
            mission_steps + 1,
            24,
        ),
        dtype=float,
    )

    estimated_spoofer_states = np.zeros(
        (
            mission_steps + 1,
            6,
        ),
        dtype=float,
    )

    covariance_history = np.zeros(
        (
            mission_steps + 1,
            6,
            6,
        ),
        dtype=float,
    )

    # IMPORTANT:
    # Native observer control representation = R^9.
    observer_controls_history = np.zeros(
        (
            mission_steps,
            9,
        ),
        dtype=float,
    )

    spoofer_controls_history = np.zeros(
        (
            mission_steps,
            3,
        ),
        dtype=float,
    )

    true_doppler_history = np.zeros(
        (
            mission_steps,
            3,
        ),
        dtype=float,
    )

    measured_doppler_history = np.zeros(
        (
            mission_steps,
            3,
        ),
        dtype=float,
    )

    measurement_noise_history = np.zeros(
        (
            mission_steps,
            3,
        ),
        dtype=float,
    )

    nis_history = np.full(
        mission_steps,
        np.nan,
        dtype=float,
    )

    innovation_rmse_history = np.full(
        mission_steps,
        np.nan,
        dtype=float,
    )

    update_accepted_history = np.zeros(
        mission_steps,
        dtype=bool,
    )

    solve_time_history = np.zeros(
        mission_steps,
        dtype=float,
    )

    solver_iterations_history = np.zeros(
        mission_steps,
        dtype=float,
    )

    solver_converged_history = np.zeros(
        mission_steps,
        dtype=bool,
    )

    replan_history = np.zeros(
        mission_steps,
        dtype=bool,
    )

    # -----------------------------------------------------------------
    # Initial history entries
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
    # Active receding-horizon control sequences
    # -----------------------------------------------------------------

    active_observer_controls = (
        warm_observer_controls.copy()
    )

    active_spoofer_controls = (
        warm_spoofer_controls.copy()
    )

    active_control_index = (
        0
    )

    last_solver_converged = (
        False
    )

    last_solver_iterations = (
        0.0
    )

    # =================================================================
    # CLOSED LOOP
    # =================================================================

    for k in range(
        mission_steps
    ):

        # =============================================================
        # 1. REPLAN ZERO-SUM GAME
        # =============================================================

        should_replan = (
            k % replan_steps == 0
            or
            active_control_index
            >= len(
                active_observer_controls
            )
        )

        if should_replan:

            replan_history[k] = (
                True
            )

            # ---------------------------------------------------------
            # Build what the observer-side planner believes.
            #
            # True observer states +
            # UKF estimated spoofer state.
            # ---------------------------------------------------------

            planning_state = (
                _planning_joint_state(
                    true_state,
                    ukf_state.mean,
                )
            )

            solve_start = (
                time.perf_counter()
            )

            solver_result = (
                solve_zero_sum_game(
                    x0=(
                        planning_state
                    ),

                    initial_observer_controls=(
                        warm_observer_controls
                    ),

                    initial_spoofer_controls=(
                        warm_spoofer_controls
                    ),

                    parameters=(
                        game_parameters
                    ),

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

            solve_time = (
                time.perf_counter()
                -
                solve_start
            )

            (
                active_observer_controls,
                active_spoofer_controls,
                last_solver_converged,
                last_solver_iterations,
            ) = _extract_solver_controls(
                solver_result
            )

            # ---------------------------------------------------------
            # Ensure solver horizon is non-empty.
            # ---------------------------------------------------------

            if (
                len(
                    active_observer_controls
                )
                ==
                0
            ):

                raise RuntimeError(
                    "Zero-sum solver returned an empty "
                    "observer-control sequence."
                )

            if (
                len(
                    active_spoofer_controls
                )
                ==
                0
            ):

                raise RuntimeError(
                    "Zero-sum solver returned an empty "
                    "spoofer-control sequence."
                )

            # ---------------------------------------------------------
            # Warm-start next game solve.
            # ---------------------------------------------------------

            warm_observer_controls = (
                _shift_warm_start(
                    active_observer_controls
                )
            )

            warm_spoofer_controls = (
                _shift_warm_start(
                    active_spoofer_controls
                )
            )

            active_control_index = (
                0
            )

        else:

            solve_time = (
                0.0
            )

        # =============================================================
        # 2. EXTRACT CURRENT GAME CONTROL
        # =============================================================

        observer_control = np.asarray(
            active_observer_controls[
                active_control_index
            ],
            dtype=float,
        )

        spoofer_control = np.asarray(
            active_spoofer_controls[
                active_control_index
            ],
            dtype=float,
        )

        observer_control = (
            _validate_observer_control(
                observer_control
            )
        )

        spoofer_control = (
            _validate_spoofer_control(
                spoofer_control
            )
        )

        # =============================================================
        # 3. ENFORCE PHYSICAL CONTROL BOUNDS
        # =============================================================

        observer_control = (
            clip_observer_control(
                observer_control,
                game_parameters,
            )
        )

        spoofer_control = (
            clip_spoofer_control(
                spoofer_control,
                game_parameters,
            )
        )

        # Clipping functions may return lists / arrays.
        observer_control = np.asarray(
            observer_control,
            dtype=float,
        )

        spoofer_control = np.asarray(
            spoofer_control,
            dtype=float,
        )

        observer_control = (
            _validate_observer_control(
                observer_control
            )
        )

        spoofer_control = (
            _validate_spoofer_control(
                spoofer_control
            )
        )

        # =============================================================
        # 4. SAVE CONTROL / SOLVER INFORMATION
        # =============================================================

        observer_controls_history[
            k
        ] = observer_control

        spoofer_controls_history[
            k
        ] = spoofer_control

        solve_time_history[
            k
        ] = solve_time

        solver_iterations_history[
            k
        ] = last_solver_iterations

        solver_converged_history[
            k
        ] = last_solver_converged

        # =============================================================
        # 5. PROPAGATE TRUE PHYSICAL SYSTEM
        # =============================================================

        next_true_state = (
            step_dynamics(
                true_state,
                observer_control,
                spoofer_control,
                game_parameters,
            )
        )

        next_true_state = np.asarray(
            next_true_state,
            dtype=float,
        )

        if next_true_state.shape != (24,):

            raise ValueError(
                "step_dynamics() returned unexpected state "
                f"shape {next_true_state.shape}; expected (24,)."
            )

        if not np.all(
            np.isfinite(
                next_true_state
            )
        ):

            raise FloatingPointError(
                "True system propagation produced "
                "non-finite state values."
            )

        true_state = (
            next_true_state
        )

        true_states[
            k + 1
        ] = true_state

        # =============================================================
        # 6. EXTRACT OBSERVER STATES AT NEW TIME
        # =============================================================

        (
            observer_positions,
            observer_velocities,
            true_spoofer_state,
        ) = _decompose_joint_state(
            true_state
        )

        # =============================================================
        # 7. GENERATE THREE SIMULTANEOUS DOPPLER MEASUREMENTS
        # =============================================================

        true_doppler = (
            _true_doppler_vector(
                true_state,
                game_parameters,
            )
        )

        measurement_noise = (
            ukf_parameters.doppler_noise_std_hz
            *
            noise_rng.normal(
                size=3
            )
        )

        measured_doppler = (
            true_doppler
            +
            measurement_noise
        )

        true_doppler_history[
            k
        ] = true_doppler

        measured_doppler_history[
            k
        ] = measured_doppler

        measurement_noise_history[
            k
        ] = measurement_noise

        # =============================================================
        # 8. UKF PREDICTION + DOPPLER UPDATE
        # =============================================================

        ukf_update = (
            ukf_step(
                state=(
                    ukf_state
                ),

                measurement=(
                    measured_doppler
                ),

                observer_positions=(
                    observer_positions
                ),

                observer_velocities=(
                    observer_velocities
                ),

                dt=(
                    dt
                ),

                parameters=(
                    ukf_parameters
                ),
            )
        )

        ukf_state = (
            ukf_update.state
        )

        # =============================================================
        # 9. SAVE UKF HISTORY
        # =============================================================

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

        nis_history[
            k
        ] = (
            ukf_update.nis
        )

        innovation_rmse_history[
            k
        ] = (
            ukf_update.innovation_rmse_hz
        )

        update_accepted_history[
            k
        ] = (
            ukf_update.accepted
        )

        # =============================================================
        # 10. ADVANCE WITHIN ACTIVE GAME PLAN
        # =============================================================

        active_control_index += (
            1
        )

    # =================================================================
    # POST-PROCESSING
    # =================================================================

    true_spoofer_states = (
        true_states[
            :,
            18:24,
        ]
    )

    state_error = (
        estimated_spoofer_states
        -
        true_spoofer_states
    )

    # -----------------------------------------------------------------
    # Position errors
    # -----------------------------------------------------------------

    position_error = (
        np.linalg.norm(
            state_error[
                :,
                :3,
            ],
            axis=1,
        )
    )

    horizontal_error = (
        np.linalg.norm(
            state_error[
                :,
                :2,
            ],
            axis=1,
        )
    )

    vertical_error = (
        np.abs(
            state_error[
                :,
                2,
            ]
        )
    )

    # -----------------------------------------------------------------
    # Velocity error
    # -----------------------------------------------------------------

    velocity_error = (
        np.linalg.norm(
            state_error[
                :,
                3:,
            ],
            axis=1,
        )
    )

    # -----------------------------------------------------------------
    # UKF position uncertainty
    #
    # sqrt(trace(P_position))
    # -----------------------------------------------------------------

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

    velocity_uncertainty = np.sqrt(
        np.trace(
            covariance_history[
                :,
                3:,
                3:,
            ],
            axis1=1,
            axis2=2,
        )
    )

    # -----------------------------------------------------------------
    # Observer trajectory decomposition
    # -----------------------------------------------------------------

    observer_positions_history = np.zeros(
        (
            mission_steps + 1,
            3,
            3,
        ),
        dtype=float,
    )

    observer_velocities_history = np.zeros(
        (
            mission_steps + 1,
            3,
            3,
        ),
        dtype=float,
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

    # -----------------------------------------------------------------
    # Return complete experiment
    # -----------------------------------------------------------------

    return {
        "time":
            time_vector,

        "true_states":
            true_states,

        "observer_positions":
            observer_positions_history,

        "observer_velocities":
            observer_velocities_history,

        "true_spoofer_states":
            true_spoofer_states,

        "estimated_spoofer_states":
            estimated_spoofer_states,

        "covariance":
            covariance_history,

        "position_uncertainty_m":
            position_uncertainty,

        "velocity_uncertainty_mps":
            velocity_uncertainty,

        "observer_controls":
            observer_controls_history,

        "spoofer_controls":
            spoofer_controls_history,

        "true_doppler_hz":
            true_doppler_history,

        "measured_doppler_hz":
            measured_doppler_history,

        "measurement_noise_hz":
            measurement_noise_history,

        "nis":
            nis_history,

        "innovation_rmse_hz":
            innovation_rmse_history,

        "update_accepted":
            update_accepted_history,

        "solver_time_s":
            solve_time_history,

        "solver_iterations":
            solver_iterations_history,

        "solver_converged":
            solver_converged_history,

        "replanned":
            replan_history,

        "state_error":
            state_error,

        "position_error_m":
            position_error,

        "horizontal_error_m":
            horizontal_error,

        "vertical_error_m":
            vertical_error,

        "velocity_error_mps":
            velocity_error,
    }