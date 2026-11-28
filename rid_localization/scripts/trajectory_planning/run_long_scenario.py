from __future__ import annotations

import csv
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from rid_localization.planning.casadi_doppler_ocp import (
    solve_doppler_information_ocp,
)
from rid_localization.planning.doppler_information import (
    doppler_state_jacobian,
)
from rid_localization.planning.trajectory_strategies import (
    circular_control,
    constant_velocity_control,
    geometry_control,
)


# ==============================================================
# Paths
# ==============================================================

PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[2]
)

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
    / "doppler"
    / "trajectory_planning"
)

RUNS_ROOT = (
    RESULTS_ROOT
    / "runs"
)

DATA_ROOT = (
    RESULTS_ROOT
    / "data"
)


# ==============================================================
# Mission configuration
# ==============================================================

MISSION_TIME_S = 60.0

SIM_DT_S = 0.1

DECISION_DT_S = 1.0

PREDICTION_HORIZON_S = 10.0

OCP_INTERVALS = 10


# ==============================================================
# UAV constraints
# ==============================================================

MAX_ACCELERATION_MPS2 = 2.0

MAX_SPEED_MPS = 15.0


# ==============================================================
# Doppler configuration
# ==============================================================

CARRIER_FREQUENCY_HZ = 2.437e9

DOPPLER_NOISE_STD_HZ = 1.0


# ==============================================================
# FIM scaling
# ==============================================================

POSITION_SCALE_M = 100.0

VELOCITY_SCALE_MPS = 10.0

REGULARIZATION = 1e-6


# ==============================================================
# OCP configuration
# ==============================================================

GAMMA_CONTROL = 1e-3


# ==============================================================
# Initial target state
# ==============================================================

TARGET_INITIAL_POSITION = np.array([
    -150.0,
    -80.0,
    80.0,
])

TARGET_INITIAL_VELOCITY = np.array([
    5.0,
    2.0,
    0.2,
])


# ==============================================================
# Initial observer states
# ==============================================================

INITIAL_OBSERVER_POSITIONS = np.array([
    [180.0,    0.0,   100.0],
    [-90.0,  155.9,   120.0],
    [-90.0, -155.9,   140.0],
])

INITIAL_OBSERVER_VELOCITIES = np.array([
    [0.0,   10.0, 0.0],
    [-8.66, -5.0, 0.0],
    [8.66,  -5.0, 0.0],
])


# ==============================================================
# Strategies
# ==============================================================

STRATEGIES = [
    "constant_velocity",
    "circular",
    "geometry",
    "fim_mpc",
]


# ==============================================================
# Result container
# ==============================================================

@dataclass
class StrategyResult:

    name: str

    time: np.ndarray

    observer_positions: np.ndarray
    observer_velocities: np.ndarray
    observer_accelerations: np.ndarray

    target_positions: np.ndarray
    target_velocities: np.ndarray

    logdet: np.ndarray
    lambda_min: np.ndarray
    lambda_max: np.ndarray
    fim_trace: np.ndarray

    control_effort: float
    path_length: float

    max_speed: float
    max_acceleration: float

    mean_ocp_solve_time: float
    p95_ocp_solve_time: float


# ==============================================================
# Utility functions
# ==============================================================

def clip_acceleration(
    acceleration: np.ndarray,
    max_acceleration: float,
) -> np.ndarray:

    acceleration = np.asarray(
        acceleration,
        dtype=float,
    )

    magnitude = float(
        np.linalg.norm(
            acceleration
        )
    )

    if magnitude <= max_acceleration:
        return acceleration.copy()

    if magnitude <= 1e-12:
        return acceleration.copy()

    return (
        acceleration
        * max_acceleration
        / magnitude
    )


def clip_accelerations(
    accelerations: np.ndarray,
) -> np.ndarray:

    result = np.asarray(
        accelerations,
        dtype=float,
    ).copy()

    for i in range(
        result.shape[0]
    ):

        result[i] = (
            clip_acceleration(
                result[i],
                MAX_ACCELERATION_MPS2,
            )
        )

    return result


def clip_velocity(
    velocity: np.ndarray,
) -> np.ndarray:

    velocity = np.asarray(
        velocity,
        dtype=float,
    )

    speed = float(
        np.linalg.norm(
            velocity
        )
    )

    if speed <= MAX_SPEED_MPS:
        return velocity.copy()

    if speed <= 1e-12:
        return velocity.copy()

    return (
        velocity
        * MAX_SPEED_MPS
        / speed
    )


# ==============================================================
# Physical target model
# ==============================================================

def target_acceleration(
    time_s: float,
) -> np.ndarray:
    """
    Mildly maneuvering physical target.

    IMPORTANT:
    The FIM-MPC controller does not know this future
    acceleration schedule.

    It assumes constant target velocity over each local
    prediction horizon.
    """

    t = float(
        time_s
    )

    # ----------------------------------------------------------
    # 0-20 s:
    # approximately constant velocity
    # ----------------------------------------------------------

    if t < 20.0:

        return np.array([
            0.0,
            0.0,
            0.0,
        ])

    # ----------------------------------------------------------
    # 20-35 s:
    # gradual horizontal maneuver
    # ----------------------------------------------------------

    if t < 35.0:

        return np.array([
            -0.10,
            0.18,
            0.0,
        ])

    # ----------------------------------------------------------
    # 35-45 s:
    # mild climb
    # ----------------------------------------------------------

    if t < 45.0:

        return np.array([
            0.0,
            0.0,
            0.08,
        ])

    # ----------------------------------------------------------
    # 45-60 s:
    # new horizontal maneuver
    # ----------------------------------------------------------

    return np.array([
        0.08,
        -0.12,
        -0.03,
    ])


def build_target_truth(
    time_vector: np.ndarray,
):
    """
    Generate the same physical target trajectory for every
    observer strategy.
    """

    num_samples = len(
        time_vector
    )

    positions = np.zeros(
        (
            num_samples,
            3,
        )
    )

    velocities = np.zeros_like(
        positions
    )

    positions[0] = (
        TARGET_INITIAL_POSITION
    )

    velocities[0] = (
        TARGET_INITIAL_VELOCITY
    )

    for k in range(
        num_samples - 1
    ):

        t = time_vector[k]

        dt = (
            time_vector[k + 1]
            - time_vector[k]
        )

        acceleration = (
            target_acceleration(
                t
            )
        )

        positions[k + 1] = (
            positions[k]
            + velocities[k] * dt
            + 0.5
            * acceleration
            * dt**2
        )

        velocities[k + 1] = (
            velocities[k]
            + acceleration
            * dt
        )

    return (
        positions,
        velocities,
    )


# ==============================================================
# Observer propagation
# ==============================================================

def propagate_observers_one_step(
    positions: np.ndarray,
    velocities: np.ndarray,
    accelerations: np.ndarray,
    dt: float,
):
    """
    Exact propagation of the double-integrator model over one
    constant-acceleration simulation interval.
    """

    next_positions = (
        positions
        + velocities * dt
        + 0.5
        * accelerations
        * dt**2
    )

    next_velocities = (
        velocities
        + accelerations
        * dt
    )

    speeds = np.linalg.norm(
        next_velocities,
        axis=1,
    )

    if np.any(
        speeds
        >
        MAX_SPEED_MPS
        + 1e-5
    ):

        print(
            "WARNING: propagated speed "
            "exceeded the nominal limit:"
        )

        print(
            speeds
        )

    return (
        next_positions,
        next_velocities,
    )


# ==============================================================
# Local FIM update
# ==============================================================

def update_local_fim(
    J: np.ndarray,
    *,
    local_target_position: np.ndarray,
    local_target_velocity: np.ndarray,
    observer_positions: np.ndarray,
    observer_velocities: np.ndarray,
    local_elapsed_time_s: float,
):
    """
    Update the scaled full-state Doppler FIM.

    The target state is interpreted locally as

        x = [p(t_decision), v(t_decision)]

    and propagated under the constant-velocity approximation
    during the current decision interval.
    """

    scaling = np.diag([
        POSITION_SCALE_M,
        POSITION_SCALE_M,
        POSITION_SCALE_M,
        VELOCITY_SCALE_MPS,
        VELOCITY_SCALE_MPS,
        VELOCITY_SCALE_MPS,
    ])

    updated = J.copy()

    for i in range(
        observer_positions.shape[0]
    ):

        H = doppler_state_jacobian(
            initial_target_position=(
                local_target_position
            ),
            target_velocity=(
                local_target_velocity
            ),
            observer_position=(
                observer_positions[i]
            ),
            observer_velocity=(
                observer_velocities[i]
            ),
            elapsed_time_s=(
                local_elapsed_time_s
            ),
            carrier_frequency_hz=(
                CARRIER_FREQUENCY_HZ
            ),
        )

        H_scaled = (
            H @ scaling
        )

        updated += (
            H_scaled.T
            @ H_scaled
            / DOPPLER_NOISE_STD_HZ**2
        )

    return updated


def get_fim_metrics(
    J: np.ndarray,
):

    symmetric = (
        0.5
        * (
            J
            + J.T
        )
    )

    eigenvalues = (
        np.linalg.eigvalsh(
            symmetric
        )
    )

    sign, logdet = (
        np.linalg.slogdet(
            symmetric
        )
    )

    if sign <= 0:

        logdet_value = np.nan

    else:

        logdet_value = float(
            logdet
        )

    return (
        logdet_value,
        float(
            eigenvalues[0]
        ),
        float(
            eigenvalues[-1]
        ),
        float(
            np.trace(
                symmetric
            )
        ),
    )


# ==============================================================
# Strategy controls
# ==============================================================

def get_heuristic_control(
    strategy: str,
    positions: np.ndarray,
    velocities: np.ndarray,
    target_position: np.ndarray,
):
    """
    Controls for non-OCP comparison strategies.
    """

    if strategy == "constant_velocity":

        accelerations = (
            constant_velocity_control(
                positions=positions,
                velocities=velocities,
            )
        )

    elif strategy == "circular":

        accelerations = (
            circular_control(
                positions=positions,
                velocities=velocities,
                target_position=target_position,
                max_acceleration=(
                    MAX_ACCELERATION_MPS2
                ),
                desired_radius=180.0,
            )
        )

    elif strategy == "geometry":

        accelerations = (
            geometry_control(
                positions=positions,
                velocities=velocities,
                target_position=target_position,
                max_acceleration=(
                    MAX_ACCELERATION_MPS2
                ),
                desired_radius=180.0,
            )
        )

    else:

        raise ValueError(
            f"Unknown heuristic strategy: {strategy}"
        )

    return clip_accelerations(
        accelerations
    )


# ==============================================================
# FIM-MPC control
# ==============================================================

def get_fim_mpc_control(
    positions: np.ndarray,
    velocities: np.ndarray,
    target_position_estimate: np.ndarray,
    target_velocity_estimate: np.ndarray,
    mission_time_s: float,
):
    """
    Solve the information-aware OCP and return only the first
    control action.

    This is the receding-horizon step.
    """
    print()
    print(
        f"OCP request at t = "
        f"{mission_time_s:.1f} s"
    )

    for i in range(3):

        print(
            f"  UAV {i + 1}: "
            f"|v| = "
            f"{np.linalg.norm(velocities[i]):.6f} m/s"
            f" | "
            f"p = "
            f"{positions[i]}"
        )

    solve_start = (
        time.perf_counter()
    )

    try:

        result = (
            solve_doppler_information_ocp(

                initial_positions=(
                    positions
                ),

                initial_velocities=(
                    velocities
                ),

                target_position=(
                    target_position_estimate
                ),

                target_velocity=(
                    target_velocity_estimate
                ),

                carrier_frequency_hz=(
                    CARRIER_FREQUENCY_HZ
                ),

                noise_std_hz=(
                    DOPPLER_NOISE_STD_HZ
                ),

                horizon_s=(
                    PREDICTION_HORIZON_S
                ),

                num_intervals=(
                    OCP_INTERVALS
                ),

                max_acceleration_mps2=(
                    MAX_ACCELERATION_MPS2
                ),

                max_speed_mps=(
                    MAX_SPEED_MPS
                ),

                gamma_control=(
                    GAMMA_CONTROL
                ),

                position_scale_m=(
                    POSITION_SCALE_M
                ),

                velocity_scale_mps=(
                    VELOCITY_SCALE_MPS
                ),

                regularization=(
                    REGULARIZATION
                ),
            )
        )

        solve_time = (
            time.perf_counter()
            - solve_start
        )

        first_control = (
            result.accelerations[
                :,
                0,
                :
            ]
        )

        first_control = (
            clip_accelerations(
                first_control
            )
        )

        return (
            first_control,
            solve_time,
        )

    except RuntimeError as error:

        print()
        print(
            "WARNING: FIM-MPC solve failed."
        )

        print(
            f"Reason: {error}"
        )

        print(
            "Using zero-acceleration fallback."
        )

        fallback = np.zeros_like(
            velocities
        )

        return (
            fallback,
            time.perf_counter()
            - solve_start,
        )


# ==============================================================
# Run one strategy
# ==============================================================

def run_strategy(
    strategy: str,
    time_vector: np.ndarray,
    target_truth_positions: np.ndarray,
    target_truth_velocities: np.ndarray,
) -> StrategyResult:

    print()
    print("=" * 88)
    print(
        f"STRATEGY: {strategy.upper()}"
    )
    print("=" * 88)

    num_samples = len(
        time_vector
    )

    num_uavs = (
        INITIAL_OBSERVER_POSITIONS.shape[0]
    )

    # ----------------------------------------------------------
    # Histories
    # ----------------------------------------------------------

    positions = np.zeros(
        (
            num_samples,
            num_uavs,
            3,
        )
    )

    velocities = np.zeros_like(
        positions
    )

    accelerations = np.zeros_like(
        positions
    )

    logdet_history = np.full(
        num_samples,
        np.nan,
    )

    lambda_min_history = np.full(
        num_samples,
        np.nan,
    )

    lambda_max_history = np.full(
        num_samples,
        np.nan,
    )

    trace_history = np.full(
        num_samples,
        np.nan,
    )

    positions[0] = (
        INITIAL_OBSERVER_POSITIONS
    )

    velocities[0] = (
        INITIAL_OBSERVER_VELOCITIES
    )

    # ----------------------------------------------------------
    # Current FIM
    # ----------------------------------------------------------

    J = (
        REGULARIZATION
        * np.eye(6)
    )

    (
        logdet_history[0],
        lambda_min_history[0],
        lambda_max_history[0],
        trace_history[0],
    ) = get_fim_metrics(
        J
    )

    # ----------------------------------------------------------
    # Decision variables
    # ----------------------------------------------------------

    current_control = np.zeros(
        (
            num_uavs,
            3,
        )
    )

    solve_times = []

    next_decision_time = 0.0

    # ----------------------------------------------------------
    # For this first deterministic experiment, all controllers
    # receive the TRUE current target state.
    #
    # This intentionally isolates trajectory-planning quality.
    #
    # Closed-loop estimation will be introduced in TP3/TP4.
    # ----------------------------------------------------------

    local_target_reference_position = (
        target_truth_positions[0].copy()
    )

    local_target_reference_velocity = (
        target_truth_velocities[0].copy()
    )

    local_reference_time = (
        time_vector[0]
    )

    # ==========================================================
    # Mission loop
    # ==============================================================

    for k in range(
        num_samples - 1
    ):

        current_time = (
            time_vector[k]
        )

        dt = (
            time_vector[k + 1]
            - time_vector[k]
        )

        # ------------------------------------------------------
        # Replanning event
        # ------------------------------------------------------

        if (
            current_time
            >= next_decision_time
            - 1e-9
        ):

            local_target_reference_position = (
                target_truth_positions[k].copy()
            )

            local_target_reference_velocity = (
                target_truth_velocities[k].copy()
            )

            local_reference_time = (
                current_time
            )

            if strategy == "fim_mpc":

                (
                    current_control,
                    solve_time,
                ) = get_fim_mpc_control(
                    positions=positions[k],
                    velocities=velocities[k],
                    target_position_estimate=(
                        local_target_reference_position
                    ),
                    target_velocity_estimate=(
                        local_target_reference_velocity
                    ),
                    mission_time_s=current_time,
                )

                print(
                    f"t = {current_time:5.1f} s"
                    f" | OCP = {solve_time:6.3f} s"
                    f" | "
                    f"||a|| = "
                    f"{np.linalg.norm(current_control, axis=1)}"
                )

            else:

                current_control = (
                    get_heuristic_control(
                        strategy=strategy,
                        positions=positions[k],
                        velocities=velocities[k],
                        target_position=(
                            local_target_reference_position
                        ),
                    )
                )

            next_decision_time += (
                DECISION_DT_S
            )

        # ------------------------------------------------------
        # Save control
        # ------------------------------------------------------

        accelerations[k] = (
            current_control
        )

        # ------------------------------------------------------
        # Propagate observers
        # ------------------------------------------------------

        (
            positions[k + 1],
            velocities[k + 1],
        ) = (
            propagate_observers_one_step(
                positions=positions[k],
                velocities=velocities[k],
                accelerations=current_control,
                dt=dt,
            )
        )

        # ------------------------------------------------------
        # Update information
        #
        # Use local target state reference corresponding to the
        # current decision epoch.
        # ------------------------------------------------------

        local_elapsed_time = (
            time_vector[k + 1]
            - local_reference_time
        )

        J = update_local_fim(
            J,
            local_target_position=(
                local_target_reference_position
            ),
            local_target_velocity=(
                local_target_reference_velocity
            ),
            observer_positions=(
                positions[k + 1]
            ),
            observer_velocities=(
                velocities[k + 1]
            ),
            local_elapsed_time_s=(
                local_elapsed_time
            ),
        )

        (
            logdet_history[k + 1],
            lambda_min_history[k + 1],
            lambda_max_history[k + 1],
            trace_history[k + 1],
        ) = get_fim_metrics(
            J
        )

    # Last acceleration for plotting convenience.
    accelerations[-1] = (
        accelerations[-2]
    )

    # ==========================================================
    # Mission metrics
    # ==============================================================

    acceleration_norms = (
        np.linalg.norm(
            accelerations,
            axis=2,
        )
    )

    speed_norms = (
        np.linalg.norm(
            velocities,
            axis=2,
        )
    )

    control_effort = float(
        np.sum(
            acceleration_norms[:-1] ** 2
        )
        * SIM_DT_S
    )

    path_length = 0.0

    for i in range(
        num_uavs
    ):

        differences = np.diff(
            positions[:, i, :],
            axis=0,
        )

        path_length += float(
            np.sum(
                np.linalg.norm(
                    differences,
                    axis=1,
                )
            )
        )

    if solve_times:

        mean_solve_time = float(
            np.mean(
                solve_times
            )
        )

        p95_solve_time = float(
            np.percentile(
                solve_times,
                95.0,
            )
        )

    else:

        mean_solve_time = 0.0
        p95_solve_time = 0.0

    print()
    print(
        f"Final logdet       : "
        f"{logdet_history[-1]:.6f}"
    )

    print(
        f"Final lambda_min   : "
        f"{lambda_min_history[-1]:.6e}"
    )

    print(
        f"Control effort     : "
        f"{control_effort:.3f}"
    )

    print(
        f"Path length        : "
        f"{path_length:.3f} m"
    )

    print(
        f"Max speed          : "
        f"{np.max(speed_norms):.3f} m/s"
    )

    print(
        f"Max acceleration   : "
        f"{np.max(acceleration_norms):.3f} m/s^2"
    )

    return StrategyResult(
        name=strategy,

        time=time_vector.copy(),

        observer_positions=(
            positions
        ),

        observer_velocities=(
            velocities
        ),

        observer_accelerations=(
            accelerations
        ),

        target_positions=(
            target_truth_positions.copy()
        ),

        target_velocities=(
            target_truth_velocities.copy()
        ),

        logdet=(
            logdet_history
        ),

        lambda_min=(
            lambda_min_history
        ),

        lambda_max=(
            lambda_max_history
        ),

        fim_trace=(
            trace_history
        ),

        control_effort=(
            control_effort
        ),

        path_length=(
            path_length
        ),

        max_speed=float(
            np.max(
                speed_norms
            )
        ),

        max_acceleration=float(
            np.max(
                acceleration_norms
            )
        ),

        mean_ocp_solve_time=(
            mean_solve_time
        ),

        p95_ocp_solve_time=(
            p95_solve_time
        ),
    )


# ==============================================================
# Saving
# ==============================================================

def save_strategy_result(
    result: StrategyResult,
):

    run_dir = (
        RUNS_ROOT
        / result.name
    )

    run_dir.mkdir(
        parents=True,
        exist_ok=True,
    )

    # ----------------------------------------------------------
    # Full numerical arrays
    # ----------------------------------------------------------

    np.savez_compressed(
        run_dir
        / "trajectory.npz",

        time=(
            result.time
        ),

        observer_positions=(
            result.observer_positions
        ),

        observer_velocities=(
            result.observer_velocities
        ),

        observer_accelerations=(
            result.observer_accelerations
        ),

        target_positions=(
            result.target_positions
        ),

        target_velocities=(
            result.target_velocities
        ),

        logdet=(
            result.logdet
        ),

        lambda_min=(
            result.lambda_min
        ),

        lambda_max=(
            result.lambda_max
        ),

        fim_trace=(
            result.fim_trace
        ),
    )

    # ----------------------------------------------------------
    # Information CSV
    # ----------------------------------------------------------

    with (
        run_dir
        / "information.csv"
    ).open(
        "w",
        encoding="utf-8",
        newline="",
    ) as file:

        writer = csv.writer(
            file
        )

        writer.writerow([
            "time_s",
            "logdet",
            "lambda_min",
            "lambda_max",
            "fim_trace",
        ])

        for k in range(
            len(
                result.time
            )
        ):

            writer.writerow([
                result.time[k],
                result.logdet[k],
                result.lambda_min[k],
                result.lambda_max[k],
                result.fim_trace[k],
            ])

    # ----------------------------------------------------------
    # Controls CSV
    # ----------------------------------------------------------

    with (
        run_dir
        / "controls.csv"
    ).open(
        "w",
        encoding="utf-8",
        newline="",
    ) as file:

        writer = csv.writer(
            file
        )

        writer.writerow([
            "time_s",
            "uav",
            "ax_mps2",
            "ay_mps2",
            "az_mps2",
            "acceleration_norm_mps2",
            "speed_mps",
        ])

        for k in range(
            len(
                result.time
            )
        ):

            for i in range(3):

                acceleration = (
                    result
                    .observer_accelerations[
                        k,
                        i,
                    ]
                )

                velocity = (
                    result
                    .observer_velocities[
                        k,
                        i,
                    ]
                )

                writer.writerow([
                    result.time[k],
                    i + 1,
                    acceleration[0],
                    acceleration[1],
                    acceleration[2],
                    np.linalg.norm(
                        acceleration
                    ),
                    np.linalg.norm(
                        velocity
                    ),
                ])


def save_summary(
    results: list[StrategyResult],
):

    DATA_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    path = (
        DATA_ROOT
        / "long_scenario_summary.csv"
    )

    with path.open(
        "w",
        encoding="utf-8",
        newline="",
    ) as file:

        writer = csv.writer(
            file
        )

        writer.writerow([
            "strategy",
            "final_logdet",
            "final_lambda_min",
            "final_lambda_max",
            "final_fim_trace",
            "control_effort",
            "path_length_m",
            "max_speed_mps",
            "max_acceleration_mps2",
            "mean_ocp_solve_time_s",
            "p95_ocp_solve_time_s",
        ])

        for result in results:

            writer.writerow([
                result.name,
                result.logdet[-1],
                result.lambda_min[-1],
                result.lambda_max[-1],
                result.fim_trace[-1],
                result.control_effort,
                result.path_length,
                result.max_speed,
                result.max_acceleration,
                result.mean_ocp_solve_time,
                result.p95_ocp_solve_time,
            ])

    print()
    print(
        f"Saved summary: {path}"
    )


# ==============================================================
# Main
# ==============================================================

def main():

    RUNS_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    DATA_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    # ----------------------------------------------------------
    # Mission time vector
    # ----------------------------------------------------------

    num_steps = int(
        round(
            MISSION_TIME_S
            / SIM_DT_S
        )
    )

    time_vector = np.linspace(
        0.0,
        MISSION_TIME_S,
        num_steps + 1,
    )

    # ----------------------------------------------------------
    # Generate one common physical target trajectory
    # ----------------------------------------------------------

    (
        target_positions,
        target_velocities,
    ) = build_target_truth(
        time_vector
    )

    print()
    print("=" * 88)
    print(
        "LONG-HORIZON DOPPLER TRAJECTORY-PLANNING EXPERIMENT"
    )
    print("=" * 88)

    print(
        f"Mission duration      : "
        f"{MISSION_TIME_S:.1f} s"
    )

    print(
        f"Simulation dt         : "
        f"{SIM_DT_S:.2f} s"
    )

    print(
        f"Decision interval     : "
        f"{DECISION_DT_S:.2f} s"
    )

    print(
        f"OCP horizon           : "
        f"{PREDICTION_HORIZON_S:.1f} s"
    )

    print(
        f"OCP intervals         : "
        f"{OCP_INTERVALS}"
    )

    print(
        f"Max UAV speed         : "
        f"{MAX_SPEED_MPS:.1f} m/s"
    )

    print(
        f"Max UAV acceleration  : "
        f"{MAX_ACCELERATION_MPS2:.1f} m/s^2"
    )

    print(
        f"Doppler sigma         : "
        f"{DOPPLER_NOISE_STD_HZ:.2f} Hz"
    )

    print(
        f"FIM-MPC gamma         : "
        f"{GAMMA_CONTROL:.3e}"
    )

    print()

    # ----------------------------------------------------------
    # Run all strategies
    # ----------------------------------------------------------

    results = []

    experiment_start = (
        time.perf_counter()
    )

    for strategy in STRATEGIES:

        strategy_start = (
            time.perf_counter()
        )

        result = run_strategy(
            strategy=strategy,
            time_vector=time_vector,
            target_truth_positions=(
                target_positions
            ),
            target_truth_velocities=(
                target_velocities
            ),
        )

        elapsed = (
            time.perf_counter()
            - strategy_start
        )

        print(
            f"Strategy runtime     : "
            f"{elapsed:.2f} s"
        )

        save_strategy_result(
            result
        )

        results.append(
            result
        )

    total_elapsed = (
        time.perf_counter()
        - experiment_start
    )

    # ----------------------------------------------------------
    # Save combined summary
    # ----------------------------------------------------------

    save_summary(
        results
    )

    # ----------------------------------------------------------
    # Console comparison
    # ----------------------------------------------------------

    print()
    print("=" * 110)
    print("STRATEGY COMPARISON")
    print("=" * 110)

    print(
        f"{'Strategy':<22}"
        f"{'logdet':>14}"
        f"{'lambda_min':>16}"
        f"{'Effort':>14}"
        f"{'Path [m]':>14}"
        f"{'Max v':>12}"
        f"{'Max a':>12}"
    )

    print("-" * 104)

    for result in results:

        print(
            f"{result.name:<22}"
            f"{result.logdet[-1]:14.3f}"
            f"{result.lambda_min[-1]:16.3e}"
            f"{result.control_effort:14.3f}"
            f"{result.path_length:14.1f}"
            f"{result.max_speed:12.3f}"
            f"{result.max_acceleration:12.3f}"
        )

    print()
    print(
        f"Total experiment time: "
        f"{total_elapsed:.2f} s"
    )

    print()
    print(
        "Saved strategy runs under:"
    )

    print(
        RUNS_ROOT
    )

    print()
    print(
        "IMPORTANT:"
    )

    print(
        "This experiment compares trajectory information only."
    )

    print(
        "It does NOT yet establish localization RMSE improvement."
    )

    print(
        "That will be tested independently with noisy Monte Carlo "
        "localization using these saved trajectories."
    )


if __name__ == "__main__":
    main()