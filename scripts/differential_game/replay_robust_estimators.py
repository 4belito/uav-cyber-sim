from __future__ import annotations

import csv
import json
from dataclasses import dataclass
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import least_squares


# =============================================================================
# PATHS
# =============================================================================

PROJECT_ROOT = Path(__file__).resolve().parents[2]

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
    / "doppler"
    / "differential_game"
)

RUNS_ROOT = RESULTS_ROOT / "runs"

OUTPUT_ROOT = RESULTS_ROOT / "estimator_replay"

DATA_ROOT = OUTPUT_ROOT / "data"

FIGURES_ROOT = OUTPUT_ROOT / "figures"


# =============================================================================
# CASES
# =============================================================================

CASES = [
    "random_random",
    "optimal_observers",
    "optimal_spoofer",
    "zero_sum",
]

CASE_LABELS = {
    "random_random":
        "Random / Random",

    "optimal_observers":
        "Optimal Obs. / Random",

    "optimal_spoofer":
        "Random / Evasive",

    "zero_sum":
        "Zero-Sum",
}


# =============================================================================
# ESTIMATORS
# =============================================================================

ESTIMATORS = [
    "E0_baseline",
    "E1_gated",
    "E2_multistart",
    "E3_map_multistart",
]

ESTIMATOR_LABELS = {
    "E0_baseline":
        "E0 — Baseline NLS",

    "E1_gated":
        "E1 — Gated NLS",

    "E2_multistart":
        "E2 — Multi-start + gating",

    "E3_map_multistart":
        "E3 — MAP multi-start + gating",
}


# =============================================================================
# PHYSICAL / MEASUREMENT PARAMETERS
# =============================================================================

C_LIGHT_MPS = 299_792_458.0

CARRIER_FREQUENCY_HZ = 2.437e9

WAVELENGTH_M = (
    C_LIGHT_MPS
    / CARRIER_FREQUENCY_HZ
)

DOPPLER_NOISE_STD_HZ = 1.0

MEASUREMENT_NOISE_SEED = 2026

WINDOW_S = 8.0


# =============================================================================
# SPOOFER LIMITS
# =============================================================================

SPOOFER_SPEED_MAX_MPS = 15.0

SPOOFER_ACCEL_MAX_MPS2 = 2.0


# =============================================================================
# GATING PARAMETERS
# =============================================================================

# Candidate must fit Doppler measurements reasonably well.
RESIDUAL_GATE_SIGMA = 4.0


# -------------------------------------------------------------------------
# Position innovation gate
#
# This is deliberately generous.
#
# Doppler-only position uncertainty can be much larger than the physical
# displacement during one time step.
# -------------------------------------------------------------------------

POSITION_GATE_BASE_M = 120.0

POSITION_GATE_SPEED_FACTOR = 2.0

POSITION_GATE_ACCEL_FACTOR = 4.0


# -------------------------------------------------------------------------
# Velocity innovation gate
# -------------------------------------------------------------------------

VELOCITY_GATE_BASE_MPS = 4.0

VELOCITY_GATE_ACCEL_FACTOR = 4.0


# =============================================================================
# MAP PRIOR
# =============================================================================

MAP_POSITION_STD_M = 120.0

MAP_VELOCITY_STD_MPS = 5.0


# =============================================================================
# MULTI-START PARAMETERS
# =============================================================================

POSITION_PERTURB_M = 100.0

VELOCITY_PERTURB_MPS = 3.0

NUM_RANDOM_STARTS = 8

MULTISTART_SEED = 8102


# =============================================================================
# NLS SETTINGS
# =============================================================================

MAX_NFEV = 500

XTOL = 1.0e-10

FTOL = 1.0e-10

GTOL = 1.0e-10


# Search bounds.
POSITION_BOUND_M = 10_000.0

VELOCITY_BOUND_MPS = 50.0


# =============================================================================
# INITIALIZATION
# =============================================================================

# Truth-free initial offset from observer centroid.
INITIAL_POSITION_OFFSET_M = np.array(
    [
        80.0,
        -60.0,
        40.0,
    ],
    dtype=float,
)

INITIAL_VELOCITY_MPS = np.zeros(
    3,
    dtype=float,
)


# =============================================================================
# RESULT CONTAINER
# =============================================================================

@dataclass(
    frozen=True
)
class CandidateResult:

    state: np.ndarray

    measurement_rmse_hz: float

    augmented_cost: float

    success: bool

    condition_number: float

    sigma_min: float

    nfev: int


# =============================================================================
# STYLE
# =============================================================================

def configure_style():

    plt.rcParams.update({
        "figure.figsize":
            (7.0, 4.5),

        "font.size":
            11,

        "axes.titlesize":
            13,

        "axes.labelsize":
            11,

        "xtick.labelsize":
            9,

        "ytick.labelsize":
            9,

        "legend.fontsize":
            8,

        "lines.linewidth":
            1.8,
    })


# =============================================================================
# DATA LOADING
# =============================================================================

def load_case(
    case_name: str,
):

    path = (
        RUNS_ROOT
        / case_name
        / "trajectory.npz"
    )

    if not path.exists():

        raise FileNotFoundError(
            f"Missing saved trajectory: {path}"
        )

    return np.load(
        path,
        allow_pickle=False,
    )


def get_array(
    data,
    keys,
    required=True,
):

    for key in keys:

        if key in data.files:

            return np.asarray(
                data[key],
                dtype=float,
            )

    if required:

        raise KeyError(
            f"None of {keys} found.\n"
            f"Available keys:\n"
            f"{data.files}"
        )

    return None


# =============================================================================
# DOPPLER MODEL
# =============================================================================

def predict_doppler_hz(
    target_position,
    target_velocity,
    observer_position,
    observer_velocity,
):

    r = (
        target_position
        - observer_position
    )

    rho = max(
        float(
            np.linalg.norm(
                r
            )
        ),
        1.0e-10,
    )

    e = (
        r / rho
    )

    q = (
        target_velocity
        - observer_velocity
    )

    return float(
        -(1.0 / WAVELENGTH_M)
        * np.dot(
            q,
            e,
        )
    )


# =============================================================================
# MEASUREMENT GENERATION
# =============================================================================

def generate_measurements(
    true_positions,
    true_velocities,
    observer_positions,
    observer_velocities,
    standardized_noise,
):

    n = (
        true_positions.shape[0]
    )

    num_observers = (
        observer_positions.shape[1]
    )

    truth = np.zeros(
        (
            n,
            num_observers,
        ),
        dtype=float,
    )

    for k in range(
        n
    ):

        for i in range(
            num_observers
        ):

            truth[k, i] = (
                predict_doppler_hz(
                    true_positions[k],
                    true_velocities[k],
                    observer_positions[k, i],
                    observer_velocities[k, i],
                )
            )

    measured = (
        truth
        +
        DOPPLER_NOISE_STD_HZ
        * standardized_noise[
            :n,
            :num_observers,
        ]
    )

    return (
        truth,
        measured,
    )


# =============================================================================
# CONSTANT-VELOCITY WINDOW MODEL
# =============================================================================

def state_at_past_time(
    current_state,
    delta_t_back,
):

    position = (
        current_state[:3]
    )

    velocity = (
        current_state[3:]
    )

    past_position = (
        position
        -
        velocity
        * delta_t_back
    )

    return (
        past_position,
        velocity,
    )


# =============================================================================
# MEASUREMENT RESIDUAL
# =============================================================================

def measurement_residual_vector(
    state,
    current_index,
    start_index,
    time,
    observer_positions,
    observer_velocities,
    measured_doppler,
):

    current_time = (
        time[current_index]
    )

    residuals = []

    for j in range(
        start_index,
        current_index + 1,
    ):

        delta_t_back = (
            current_time
            -
            time[j]
        )

        (
            target_position,
            target_velocity,
        ) = state_at_past_time(
            state,
            delta_t_back,
        )

        for i in range(
            observer_positions.shape[1]
        ):

            predicted = (
                predict_doppler_hz(
                    target_position,
                    target_velocity,
                    observer_positions[
                        j,
                        i,
                    ],
                    observer_velocities[
                        j,
                        i,
                    ],
                )
            )

            residuals.append(
                (
                    predicted
                    -
                    measured_doppler[
                        j,
                        i,
                    ]
                )
                /
                DOPPLER_NOISE_STD_HZ
            )

    return np.asarray(
        residuals,
        dtype=float,
    )


# =============================================================================
# MAP PRIOR RESIDUAL
# =============================================================================

def map_residual_vector(
    state,
    predicted_state,
):

    position_prior = (
        state[:3]
        -
        predicted_state[:3]
    ) / MAP_POSITION_STD_M

    velocity_prior = (
        state[3:]
        -
        predicted_state[3:]
    ) / MAP_VELOCITY_STD_MPS

    return np.concatenate([
        position_prior,
        velocity_prior,
    ])


# =============================================================================
# COMBINED RESIDUAL
# =============================================================================

def combined_residual_vector(
    state,
    current_index,
    start_index,
    time,
    observer_positions,
    observer_velocities,
    measured_doppler,
    predicted_state,
    use_map_prior,
):

    measurement = (
        measurement_residual_vector(
            state,
            current_index,
            start_index,
            time,
            observer_positions,
            observer_velocities,
            measured_doppler,
        )
    )

    if not use_map_prior:

        return measurement

    prior = (
        map_residual_vector(
            state,
            predicted_state,
        )
    )

    return np.concatenate([
        measurement,
        prior,
    ])


# =============================================================================
# STATE PREDICTION
# =============================================================================

def predict_state(
    previous_state,
    dt,
):

    predicted = (
        previous_state.copy()
    )

    predicted[:3] = (
        previous_state[:3]
        +
        previous_state[3:]
        * dt
    )

    return predicted


# =============================================================================
# INITIAL GUESS
# =============================================================================

def geometric_initial_guess(
    observer_positions,
):

    centroid = np.mean(
        observer_positions,
        axis=0,
    )

    return np.concatenate([
        centroid
        +
        INITIAL_POSITION_OFFSET_M,

        INITIAL_VELOCITY_MPS,
    ])


# =============================================================================
# MULTI-START GENERATION
# =============================================================================

def build_multistarts(
    predicted_state,
    rng,
):

    starts = [
        predicted_state.copy()
    ]

    # Position axis perturbations.
    for axis in range(3):

        for sign in (
            -1.0,
            1.0,
        ):

            candidate = (
                predicted_state.copy()
            )

            candidate[axis] += (
                sign
                * POSITION_PERTURB_M
            )

            starts.append(
                candidate
            )

    # Velocity axis perturbations.
    for axis in range(3):

        for sign in (
            -1.0,
            1.0,
        ):

            candidate = (
                predicted_state.copy()
            )

            candidate[
                3 + axis
            ] += (
                sign
                * VELOCITY_PERTURB_MPS
            )

            starts.append(
                candidate
            )

    # Random starts.
    for _ in range(
        NUM_RANDOM_STARTS
    ):

        candidate = (
            predicted_state.copy()
        )

        direction_p = (
            rng.normal(
                size=3
            )
        )

        direction_p /= max(
            np.linalg.norm(
                direction_p
            ),
            1.0e-12,
        )

        direction_v = (
            rng.normal(
                size=3
            )
        )

        direction_v /= max(
            np.linalg.norm(
                direction_v
            ),
            1.0e-12,
        )

        candidate[:3] += (
            rng.uniform(
                0.25,
                1.0,
            )
            * POSITION_PERTURB_M
            * direction_p
        )

        candidate[3:] += (
            rng.uniform(
                0.25,
                1.0,
            )
            * VELOCITY_PERTURB_MPS
            * direction_v
        )

        starts.append(
            candidate
        )

    return starts


# =============================================================================
# STATE BOUNDS
# =============================================================================

def state_bounds(
    observer_positions_window,
):

    center = np.mean(
        observer_positions_window.reshape(
            -1,
            3,
        ),
        axis=0,
    )

    lower = np.concatenate([
        center
        -
        POSITION_BOUND_M,

        -VELOCITY_BOUND_MPS
        * np.ones(3),
    ])

    upper = np.concatenate([
        center
        +
        POSITION_BOUND_M,

        VELOCITY_BOUND_MPS
        * np.ones(3),
    ])

    return (
        lower,
        upper,
    )


# =============================================================================
# SOLVE ONE CANDIDATE
# =============================================================================

def solve_candidate(
    initial_state,
    current_index,
    start_index,
    time,
    observer_positions,
    observer_velocities,
    measured_doppler,
    predicted_state,
    use_map_prior,
):

    (
        lower,
        upper,
    ) = state_bounds(
        observer_positions[
            start_index:
            current_index + 1
        ]
    )

    initial_state = np.minimum(
        np.maximum(
            initial_state,
            lower + 1.0e-8,
        ),
        upper - 1.0e-8,
    )

    result = least_squares(
        combined_residual_vector,

        x0=initial_state,

        bounds=(
            lower,
            upper,
        ),

        args=(
            current_index,
            start_index,
            time,
            observer_positions,
            observer_velocities,
            measured_doppler,
            predicted_state,
            use_map_prior,
        ),

        method="trf",

        max_nfev=(
            MAX_NFEV
        ),

        xtol=(
            XTOL
        ),

        ftol=(
            FTOL
        ),

        gtol=(
            GTOL
        ),
    )

    state = np.asarray(
        result.x,
        dtype=float,
    )

    measurement_residual = (
        measurement_residual_vector(
            state,
            current_index,
            start_index,
            time,
            observer_positions,
            observer_velocities,
            measured_doppler,
        )
    )

    measurement_rmse = float(
        np.sqrt(
            np.mean(
                (
                    measurement_residual
                    * DOPPLER_NOISE_STD_HZ
                ) ** 2
            )
        )
    )

    full_residual = (
        combined_residual_vector(
            state,
            current_index,
            start_index,
            time,
            observer_positions,
            observer_velocities,
            measured_doppler,
            predicted_state,
            use_map_prior,
        )
    )

    augmented_cost = float(
        0.5
        * np.dot(
            full_residual,
            full_residual,
        )
    )

    try:

        jacobian = np.asarray(
            result.jac,
            dtype=float,
        )

        singular_values = (
            np.linalg.svd(
                jacobian,
                compute_uv=False,
            )
        )

        sigma_min = float(
            singular_values[-1]
        )

        if sigma_min > 1.0e-14:

            condition_number = float(
                singular_values[0]
                /
                sigma_min
            )

        else:

            condition_number = (
                np.inf
            )

    except (
        np.linalg.LinAlgError,
        ValueError,
    ):

        sigma_min = np.nan

        condition_number = (
            np.inf
        )

    return CandidateResult(
        state=state,

        measurement_rmse_hz=(
            measurement_rmse
        ),

        augmented_cost=(
            augmented_cost
        ),

        success=bool(
            result.success
            and np.all(
                np.isfinite(
                    state
                )
            )
        ),

        condition_number=(
            condition_number
        ),

        sigma_min=(
            sigma_min
        ),

        nfev=int(
            result.nfev
        ),
    )


# =============================================================================
# GATES
# =============================================================================

def gate_thresholds(
    dt,
):

    position_gate = (
        POSITION_GATE_BASE_M
        +
        POSITION_GATE_SPEED_FACTOR
        * SPOOFER_SPEED_MAX_MPS
        * dt
        +
        POSITION_GATE_ACCEL_FACTOR
        * 0.5
        * SPOOFER_ACCEL_MAX_MPS2
        * dt**2
    )

    velocity_gate = (
        VELOCITY_GATE_BASE_MPS
        +
        VELOCITY_GATE_ACCEL_FACTOR
        * SPOOFER_ACCEL_MAX_MPS2
        * dt
    )

    residual_gate = (
        RESIDUAL_GATE_SIGMA
        * DOPPLER_NOISE_STD_HZ
    )

    return (
        position_gate,
        velocity_gate,
        residual_gate,
    )


def candidate_gate(
    candidate,
    predicted_state,
    dt,
):

    (
        position_gate,
        velocity_gate,
        residual_gate,
    ) = gate_thresholds(
        dt
    )

    position_innovation = float(
        np.linalg.norm(
            candidate.state[:3]
            -
            predicted_state[:3]
        )
    )

    velocity_innovation = float(
        np.linalg.norm(
            candidate.state[3:]
            -
            predicted_state[3:]
        )
    )

    residual_ok = (
        np.isfinite(
            candidate.measurement_rmse_hz
        )
        and
        candidate.measurement_rmse_hz
        <= residual_gate
    )

    position_ok = (
        position_innovation
        <= position_gate
    )

    velocity_ok = (
        velocity_innovation
        <= velocity_gate
    )

    accepted = bool(
        candidate.success
        and residual_ok
        and position_ok
        and velocity_ok
    )

    return (
        accepted,
        position_innovation,
        velocity_innovation,
    )


# =============================================================================
# RUN ONE ESTIMATOR
# =============================================================================

def run_estimator(
    estimator_name,
    time,
    observer_positions,
    observer_velocities,
    measured_doppler,
):

    dt = float(
        np.median(
            np.diff(
                time
            )
        )
    )

    window_steps = max(
        2,
        int(
            round(
                WINDOW_S
                / dt
            )
        ),
    )

    n = len(
        time
    )

    estimates = np.full(
        (
            n,
            6,
        ),
        np.nan,
    )

    accepted = np.zeros(
        n,
        dtype=bool,
    )

    fallback_used = np.zeros(
        n,
        dtype=bool,
    )

    measurement_rmse = np.full(
        n,
        np.nan,
    )

    augmented_cost = np.full(
        n,
        np.nan,
    )

    condition_number = np.full(
        n,
        np.nan,
    )

    sigma_min = np.full(
        n,
        np.nan,
    )

    position_innovation = np.full(
        n,
        np.nan,
    )

    velocity_innovation = np.full(
        n,
        np.nan,
    )

    num_candidates = np.zeros(
        n,
        dtype=int,
    )

    num_accepted_candidates = np.zeros(
        n,
        dtype=int,
    )

    rng = np.random.default_rng(
        MULTISTART_SEED
        +
        ESTIMATORS.index(
            estimator_name
        )
    )

    previous_estimate = None

    for k in range(
        n
    ):

        start_index = max(
            0,
            k
            -
            window_steps
            + 1,
        )

        # Need temporal information.
        if (
            k
            - start_index
            + 1
            <
            3
        ):

            continue

        if previous_estimate is None:

            predicted_state = (
                geometric_initial_guess(
                    observer_positions[k]
                )
            )

        else:

            predicted_state = (
                predict_state(
                    previous_estimate,
                    dt,
                )
            )

        if estimator_name in (
            "E0_baseline",
            "E1_gated",
        ):

            starts = [
                predicted_state.copy()
            ]

        else:

            starts = (
                build_multistarts(
                    predicted_state,
                    rng,
                )
            )

        use_map_prior = (
            estimator_name
            ==
            "E3_map_multistart"
        )

        candidates = []

        for initial_state in starts:

            try:

                candidate = (
                    solve_candidate(
                        initial_state,
                        k,
                        start_index,
                        time,
                        observer_positions,
                        observer_velocities,
                        measured_doppler,
                        predicted_state,
                        use_map_prior,
                    )
                )

                candidates.append(
                    candidate
                )

            except (
                ValueError,
                FloatingPointError,
                np.linalg.LinAlgError,
            ):

                continue

        num_candidates[k] = (
            len(
                candidates
            )
        )

        if not candidates:

            if (
                estimator_name
                !=
                "E0_baseline"
                and
                previous_estimate
                is not None
            ):

                estimates[k] = (
                    predicted_state
                )

                fallback_used[k] = (
                    True
                )

                previous_estimate = (
                    predicted_state.copy()
                )

            continue

        # =========================================================
        # E0 BASELINE
        # =========================================================

        if estimator_name == "E0_baseline":

            best = min(
                candidates,
                key=lambda candidate:
                    candidate.measurement_rmse_hz,
            )

            estimates[k] = (
                best.state
            )

            accepted[k] = (
                best.success
            )

            measurement_rmse[k] = (
                best.measurement_rmse_hz
            )

            augmented_cost[k] = (
                best.augmented_cost
            )

            condition_number[k] = (
                best.condition_number
            )

            sigma_min[k] = (
                best.sigma_min
            )

            position_innovation[k] = (
                np.linalg.norm(
                    best.state[:3]
                    -
                    predicted_state[:3]
                )
            )

            velocity_innovation[k] = (
                np.linalg.norm(
                    best.state[3:]
                    -
                    predicted_state[3:]
                )
            )

            if best.success:

                previous_estimate = (
                    best.state.copy()
                )

            continue

        # =========================================================
        # E1 / E2 / E3 GATING
        # =========================================================

        gated_candidates = []

        for candidate in candidates:

            (
                is_accepted,
                p_innovation,
                v_innovation,
            ) = candidate_gate(
                candidate,
                predicted_state,
                dt,
            )

            if is_accepted:

                gated_candidates.append(
                    (
                        candidate,
                        p_innovation,
                        v_innovation,
                    )
                )

        num_accepted_candidates[k] = (
            len(
                gated_candidates
            )
        )

        if gated_candidates:

            if use_map_prior:

                (
                    best,
                    p_innovation,
                    v_innovation,
                ) = min(
                    gated_candidates,
                    key=lambda item:
                        item[
                            0
                        ].augmented_cost,
                )

            else:

                (
                    best,
                    p_innovation,
                    v_innovation,
                ) = min(
                    gated_candidates,
                    key=lambda item:
                        item[
                            0
                        ].measurement_rmse_hz,
                )

            estimates[k] = (
                best.state
            )

            accepted[k] = (
                True
            )

            measurement_rmse[k] = (
                best.measurement_rmse_hz
            )

            augmented_cost[k] = (
                best.augmented_cost
            )

            condition_number[k] = (
                best.condition_number
            )

            sigma_min[k] = (
                best.sigma_min
            )

            position_innovation[k] = (
                p_innovation
            )

            velocity_innovation[k] = (
                v_innovation
            )

            previous_estimate = (
                best.state.copy()
            )

        elif previous_estimate is not None:

            # -----------------------------------------------------
            # Reject bad NLS branch.
            #
            # Continue from physically propagated state instead.
            # -----------------------------------------------------

            estimates[k] = (
                predicted_state
            )

            fallback_used[k] = (
                True
            )

            previous_estimate = (
                predicted_state.copy()
            )

            # Save diagnostics of best rejected solution.
            best = min(
                candidates,
                key=lambda candidate:
                    candidate.measurement_rmse_hz,
            )

            measurement_rmse[k] = (
                best.measurement_rmse_hz
            )

            augmented_cost[k] = (
                best.augmented_cost
            )

            condition_number[k] = (
                best.condition_number
            )

            sigma_min[k] = (
                best.sigma_min
            )

            position_innovation[k] = (
                np.linalg.norm(
                    best.state[:3]
                    -
                    predicted_state[:3]
                )
            )

            velocity_innovation[k] = (
                np.linalg.norm(
                    best.state[3:]
                    -
                    predicted_state[3:]
                )
            )

    return {
        "state_estimate":
            estimates,

        "accepted":
            accepted,

        "fallback_used":
            fallback_used,

        "measurement_rmse_hz":
            measurement_rmse,

        "augmented_cost":
            augmented_cost,

        "condition_number":
            condition_number,

        "sigma_min":
            sigma_min,

        "position_innovation_m":
            position_innovation,

        "velocity_innovation_mps":
            velocity_innovation,

        "num_candidates":
            num_candidates,

        "num_accepted_candidates":
            num_accepted_candidates,
    }


# =============================================================================
# ERROR CALCULATION
# =============================================================================

def calculate_errors(
    estimate,
    true_position,
    true_velocity,
):

    position_estimate = (
        estimate[:, :3]
    )

    velocity_estimate = (
        estimate[:, 3:]
    )

    valid = np.all(
        np.isfinite(
            estimate
        ),
        axis=1,
    )

    position_error = np.full(
        len(
            estimate
        ),
        np.nan,
    )

    horizontal_error = (
        position_error.copy()
    )

    vertical_error = (
        position_error.copy()
    )

    velocity_error = (
        position_error.copy()
    )

    delta_position = (
        position_estimate[valid]
        -
        true_position[valid]
    )

    delta_velocity = (
        velocity_estimate[valid]
        -
        true_velocity[valid]
    )

    position_error[valid] = (
        np.linalg.norm(
            delta_position,
            axis=1,
        )
    )

    horizontal_error[valid] = (
        np.linalg.norm(
            delta_position[:, :2],
            axis=1,
        )
    )

    vertical_error[valid] = (
        np.abs(
            delta_position[:, 2]
        )
    )

    velocity_error[valid] = (
        np.linalg.norm(
            delta_velocity,
            axis=1,
        )
    )

    return {
        "valid":
            valid,

        "position_error_m":
            position_error,

        "horizontal_error_m":
            horizontal_error,

        "vertical_error_m":
            vertical_error,

        "velocity_error_mps":
            velocity_error,
    }


# =============================================================================
# SUMMARY
# =============================================================================

def summarize_errors(
    errors,
    estimator_result,
):

    def rmse(
        values,
    ):

        values = values[
            np.isfinite(
                values
            )
        ]

        if values.size == 0:

            return np.nan

        return float(
            np.sqrt(
                np.mean(
                    values**2
                )
            )
        )

    position_error = (
        errors[
            "position_error_m"
        ]
    )

    finite_position = (
        position_error[
            np.isfinite(
                position_error
            )
        ]
    )

    return {
        "rmse_3d_m":
            rmse(
                position_error
            ),

        "rmse_horizontal_m":
            rmse(
                errors[
                    "horizontal_error_m"
                ]
            ),

        "rmse_vertical_m":
            rmse(
                errors[
                    "vertical_error_m"
                ]
            ),

        "velocity_rmse_mps":
            rmse(
                errors[
                    "velocity_error_mps"
                ]
            ),

        "p95_position_error_m":
            (
                float(
                    np.percentile(
                        finite_position,
                        95.0,
                    )
                )
                if finite_position.size
                else np.nan
            ),

        "availability":
            float(
                np.mean(
                    errors[
                        "valid"
                    ]
                )
            ),

        "accepted_fraction":
            float(
                np.mean(
                    estimator_result[
                        "accepted"
                    ]
                )
            ),

        "fallback_fraction":
            float(
                np.mean(
                    estimator_result[
                        "fallback_used"
                    ]
                )
            ),

        "median_residual_hz":
            float(
                np.nanmedian(
                    estimator_result[
                        "measurement_rmse_hz"
                    ]
                )
            ),
    }


# =============================================================================
# SAVE FIGURE
# =============================================================================

def save_figure(
    fig,
    name,
):

    FIGURES_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    fig.savefig(
        FIGURES_ROOT
        / f"{name}.png",
        dpi=300,
        bbox_inches="tight",
    )

    fig.savefig(
        FIGURES_ROOT
        / f"{name}.pdf",
        bbox_inches="tight",
    )

    plt.close(
        fig
    )


# =============================================================================
# PLOT ONE CASE
# =============================================================================

def plot_case(
    case_name,
    time,
    results,
):

    # -----------------------------------------------------------------
    # Horizontal error
    # -----------------------------------------------------------------

    fig, ax = plt.subplots()

    for estimator in ESTIMATORS:

        ax.plot(
            time,
            results[
                estimator
            ][
                "errors"
            ][
                "horizontal_error_m"
            ],
            label=(
                ESTIMATOR_LABELS[
                    estimator
                ]
            ),
        )

    ax.set_title(
        f"{CASE_LABELS[case_name]} — "
        "Horizontal Localization Error"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Horizontal error [m]"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    ax.legend(
        frameon=False,
    )

    fig.tight_layout()

    save_figure(
        fig,
        f"{case_name}_robust_estimator_horizontal_error",
    )

    # -----------------------------------------------------------------
    # Residual
    # -----------------------------------------------------------------

    fig, ax = plt.subplots()

    for estimator in ESTIMATORS:

        ax.plot(
            time,
            results[
                estimator
            ][
                "result"
            ][
                "measurement_rmse_hz"
            ],
            label=(
                ESTIMATOR_LABELS[
                    estimator
                ]
            ),
        )

    ax.axhline(
        DOPPLER_NOISE_STD_HZ,
        linestyle="--",
        label=r"$\sigma_f$",
    )

    ax.axhline(
        RESIDUAL_GATE_SIGMA
        *
        DOPPLER_NOISE_STD_HZ,
        linestyle=":",
        label="Residual gate",
    )

    ax.set_title(
        f"{CASE_LABELS[case_name]} — "
        "Doppler Residual"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Residual RMSE [Hz]"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    ax.legend(
        frameon=False,
    )

    fig.tight_layout()

    save_figure(
        fig,
        f"{case_name}_robust_estimator_residual",
    )


# =============================================================================
# SUMMARY CSV
# =============================================================================

def save_summary(
    rows,
):

    DATA_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    path = (
        DATA_ROOT
        /
        "estimator_comparison_summary.csv"
    )

    fields = [
        "case",
        "estimator",
        "rmse_3d_m",
        "rmse_horizontal_m",
        "rmse_vertical_m",
        "velocity_rmse_mps",
        "p95_position_error_m",
        "availability",
        "accepted_fraction",
        "fallback_fraction",
        "median_residual_hz",
    ]

    with path.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.DictWriter(
            file,
            fieldnames=fields,
        )

        writer.writeheader()

        writer.writerows(
            rows
        )

    return path


# =============================================================================
# PRINT SUMMARY
# =============================================================================

def print_summary(
    case_name,
    rows,
):

    print()
    print("=" * 130)

    print(
        f"{CASE_LABELS[case_name]} "
        "— ROBUST ESTIMATOR COMPARISON"
    )

    print("=" * 130)

    print(
        f"{'Estimator':<24}"
        f"{'RMSE [m]':>12}"
        f"{'H [m]':>11}"
        f"{'V [m]':>11}"
        f"{'Vel [m/s]':>13}"
        f"{'P95 [m]':>12}"
        f"{'Avail':>10}"
        f"{'Accept':>10}"
        f"{'Fallback':>11}"
        f"{'Med resid':>12}"
    )

    print("-" * 130)

    for row in rows:

        print(
            f"{row['estimator']:<24}"
            f"{row['rmse_3d_m']:12.2f}"
            f"{row['rmse_horizontal_m']:11.2f}"
            f"{row['rmse_vertical_m']:11.2f}"
            f"{row['velocity_rmse_mps']:13.3f}"
            f"{row['p95_position_error_m']:12.2f}"
            f"{100 * row['availability']:9.1f}%"
            f"{100 * row['accepted_fraction']:9.1f}%"
            f"{100 * row['fallback_fraction']:10.1f}%"
            f"{row['median_residual_hz']:12.3f}"
        )


# =============================================================================
# MAIN
# =============================================================================

def main():

    configure_style()

    OUTPUT_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    DATA_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    FIGURES_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    print()
    print("=" * 100)

    print(
        "ROBUST DOPPLER ESTIMATOR REPLAY"
    )

    print("=" * 100)

    print(
        f"Window              : "
        f"{WINDOW_S:.1f} s"
    )

    print(
        f"Doppler sigma       : "
        f"{DOPPLER_NOISE_STD_HZ:.1f} Hz"
    )

    print(
        f"Residual gate       : "
        f"{RESIDUAL_GATE_SIGMA:.1f} sigma"
    )

    print(
        f"MAP position std    : "
        f"{MAP_POSITION_STD_M:.1f} m"
    )

    print(
        f"MAP velocity std    : "
        f"{MAP_VELOCITY_STD_MPS:.1f} m/s"
    )

    print(
        f"Random extra starts : "
        f"{NUM_RANDOM_STARTS}"
    )

    print()
    print(
        "Existing game trajectories are reused."
    )

    # -----------------------------------------------------------------
    # Common normalized noise
    # -----------------------------------------------------------------

    first_data = load_case(
        CASES[0]
    )

    first_time = get_array(
        first_data,
        [
            "time",
        ],
    )

    first_observers = get_array(
        first_data,
        [
            "observer_positions",
        ],
    )

    rng = np.random.default_rng(
        MEASUREMENT_NOISE_SEED
    )

    standardized_noise = (
        rng.normal(
            size=(
                len(
                    first_time
                ),
                first_observers.shape[1],
            )
        )
    )

    summary_rows = []

    # -----------------------------------------------------------------
    # Cases
    # -----------------------------------------------------------------

    for case_name in CASES:

        print()
        print(
            f"Processing "
            f"{CASE_LABELS[case_name]}..."
        )

        data = load_case(
            case_name
        )

        time = get_array(
            data,
            [
                "time",
            ],
        )

        observer_positions = (
            get_array(
                data,
                [
                    "observer_positions",
                ],
            )
        )

        observer_velocities = (
            get_array(
                data,
                [
                    "observer_velocities",
                ],
            )
        )

        true_position = (
            get_array(
                data,
                [
                    "spoofer_positions",
                    "spoofer_position",
                ],
            )
        )

        true_velocity = (
            get_array(
                data,
                [
                    "spoofer_velocities",
                    "spoofer_velocity",
                ],
            )
        )

        (
            true_doppler,
            measured_doppler,
        ) = generate_measurements(
            true_position,
            true_velocity,
            observer_positions,
            observer_velocities,
            standardized_noise,
        )

        results = {}

        case_rows = []

        for estimator_name in ESTIMATORS:

            print(
                "  ",
                ESTIMATOR_LABELS[
                    estimator_name
                ],
            )

            estimator_result = (
                run_estimator(
                    estimator_name,
                    time,
                    observer_positions,
                    observer_velocities,
                    measured_doppler,
                )
            )

            errors = calculate_errors(
                estimator_result[
                    "state_estimate"
                ],
                true_position,
                true_velocity,
            )

            summary = summarize_errors(
                errors,
                estimator_result,
            )

            row = {
                "case":
                    case_name,

                "estimator":
                    estimator_name,

                **summary,
            }

            summary_rows.append(
                row
            )

            case_rows.append(
                row
            )

            results[
                estimator_name
            ] = {
                "result":
                    estimator_result,

                "errors":
                    errors,
            }

        print_summary(
            case_name,
            case_rows,
        )

        plot_case(
            case_name,
            time,
            results,
        )

    # -----------------------------------------------------------------
    # Save summary
    # -----------------------------------------------------------------

    path = save_summary(
        summary_rows
    )

    settings = {
        "window_s":
            WINDOW_S,

        "doppler_noise_std_hz":
            DOPPLER_NOISE_STD_HZ,

        "residual_gate_sigma":
            RESIDUAL_GATE_SIGMA,

        "map_position_std_m":
            MAP_POSITION_STD_M,

        "map_velocity_std_mps":
            MAP_VELOCITY_STD_MPS,

        "num_random_starts":
            NUM_RANDOM_STARTS,
    }

    with (
        OUTPUT_ROOT
        / "settings.json"
    ).open(
        "w",
        encoding="utf-8",
    ) as file:

        json.dump(
            settings,
            file,
            indent=2,
        )

    print()
    print("=" * 100)

    print(
        "ESTIMATOR REPLAY COMPLETE"
    )

    print("=" * 100)

    print(
        f"Summary: {path}"
    )

    print(
        f"Figures: {FIGURES_ROOT}"
    )


if __name__ == "__main__":
    main()