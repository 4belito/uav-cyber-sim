from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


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

OUTPUT_ROOT = (
    RESULTS_ROOT
    / "bayesian_estimator_replay"
)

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
        "Optimal Observer / Random",

    "optimal_spoofer":
        "Random / Evasive",

    "zero_sum":
        "Zero-Sum",
}

FILTERS = [
    "EKF",
    "UKF",
]


# =============================================================================
# RF / DOPPLER
# =============================================================================

C_LIGHT_MPS = 299_792_458.0

CARRIER_FREQUENCY_HZ = 2.437e9

WAVELENGTH_M = (
    C_LIGHT_MPS
    / CARRIER_FREQUENCY_HZ
)

DOPPLER_NOISE_STD_HZ = 1.0

MEASUREMENT_NOISE_SEED = 2026


# =============================================================================
# DYNAMIC MODEL
# =============================================================================

# Unknown acceleration is modeled as process noise.
#
# This parameter is important and should later be swept.
PROCESS_ACCEL_STD_MPS2 = 1.5


# =============================================================================
# INITIAL BELIEF
# =============================================================================

INITIAL_POSITION_STD_M = 300.0

INITIAL_VELOCITY_STD_MPS = 10.0


# Truth-independent initial position.
#
# We initialize from the observer centroid plus a fixed offset.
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
# INNOVATION GATING
# =============================================================================

ENABLE_NIS_GATING = True


# Approximately conservative for 3 simultaneous Doppler measurements.
NIS_GATE = 16.27


# =============================================================================
# UKF PARAMETERS
# =============================================================================

UKF_ALPHA = 0.3

UKF_BETA = 2.0

UKF_KAPPA = 0.0


# =============================================================================
# NUMERICAL
# =============================================================================

EPS = 1.0e-9

RANGE_EPS_M = 1.0e-6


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
# LOAD DATA
# =============================================================================

def load_case(
    case_name,
):

    path = (
        RUNS_ROOT
        / case_name
        / "trajectory.npz"
    )

    if not path.exists():

        raise FileNotFoundError(
            f"Missing trajectory: {path}"
        )

    return np.load(
        path,
        allow_pickle=False,
    )


def get_array(
    data,
    keys,
):

    for key in keys:

        if key in data.files:

            return np.asarray(
                data[key],
                dtype=float,
            )

    raise KeyError(
        f"None of {keys} found.\n"
        f"Available keys:\n"
        f"{data.files}"
    )


# =============================================================================
# CONSTANT-VELOCITY MODEL
# =============================================================================

def state_transition_matrix(
    dt,
):

    F = np.eye(
        6
    )

    F[
        :3,
        3:
    ] = (
        dt
        * np.eye(3)
    )

    return F


# =============================================================================
# PROCESS NOISE
# =============================================================================

def process_noise_covariance(
    dt,
    acceleration_std,
):

    """
    White-acceleration process-noise model.

    For each Cartesian axis:

        p_{k+1}
        =
        p_k
        +
        dt v_k
        +
        0.5 dt^2 a

        v_{k+1}
        =
        v_k
        +
        dt a
    """

    sigma2 = (
        acceleration_std**2
    )

    Q = np.zeros(
        (
            6,
            6,
        )
    )

    for axis in range(
        3
    ):

        p = axis

        v = (
            axis + 3
        )

        Q[p, p] = (
            0.25
            * dt**4
            * sigma2
        )

        Q[p, v] = (
            0.5
            * dt**3
            * sigma2
        )

        Q[v, p] = (
            0.5
            * dt**3
            * sigma2
        )

        Q[v, v] = (
            dt**2
            * sigma2
        )

    return Q


# =============================================================================
# DOPPLER MODEL
# =============================================================================

def doppler_one(
    state,
    observer_position,
    observer_velocity,
):

    target_position = (
        state[:3]
    )

    target_velocity = (
        state[3:]
    )

    relative_position = (
        target_position
        -
        observer_position
    )

    distance = max(
        float(
            np.linalg.norm(
                relative_position
            )
        ),
        RANGE_EPS_M,
    )

    los = (
        relative_position
        /
        distance
    )

    relative_velocity = (
        target_velocity
        -
        observer_velocity
    )

    return float(
        -(1.0 / WAVELENGTH_M)
        *
        np.dot(
            relative_velocity,
            los,
        )
    )


def measurement_function(
    state,
    observer_positions,
    observer_velocities,
):

    number_observers = (
        observer_positions.shape[0]
    )

    z = np.zeros(
        number_observers
    )

    for i in range(
        number_observers
    ):

        z[i] = (
            doppler_one(
                state,
                observer_positions[i],
                observer_velocities[i],
            )
        )

    return z


# =============================================================================
# ANALYTIC DOPPLER JACOBIAN FOR EKF
# =============================================================================

def doppler_jacobian_one(
    state,
    observer_position,
    observer_velocity,
):

    position = (
        state[:3]
    )

    velocity = (
        state[3:]
    )

    r = (
        position
        -
        observer_position
    )

    rho = max(
        float(
            np.linalg.norm(
                r
            )
        ),
        RANGE_EPS_M,
    )

    e = (
        r / rho
    )

    q = (
        velocity
        -
        observer_velocity
    )

    projection = (
        np.eye(3)
        -
        np.outer(
            e,
            e,
        )
    )

    dh_dp = (
        -(1.0 / WAVELENGTH_M)
        *
        (
            projection
            @ q
        )
        /
        rho
    )

    dh_dv = (
        -(1.0 / WAVELENGTH_M)
        *
        e
    )

    return np.concatenate([
        dh_dp,
        dh_dv,
    ])


def measurement_jacobian(
    state,
    observer_positions,
    observer_velocities,
):

    number_observers = (
        observer_positions.shape[0]
    )

    H = np.zeros(
        (
            number_observers,
            6,
        )
    )

    for i in range(
        number_observers
    ):

        H[i] = (
            doppler_jacobian_one(
                state,
                observer_positions[i],
                observer_velocities[i],
            )
        )

    return H


# =============================================================================
# MEASUREMENT GENERATION
# =============================================================================

def generate_measurements(
    true_positions,
    true_velocities,
    observer_positions,
    observer_velocities,
    normalized_noise,
):

    number_times = (
        len(
            true_positions
        )
    )

    number_observers = (
        observer_positions.shape[1]
    )

    truth = np.zeros(
        (
            number_times,
            number_observers,
        )
    )

    for k in range(
        number_times
    ):

        state = np.concatenate([
            true_positions[k],
            true_velocities[k],
        ])

        truth[k] = (
            measurement_function(
                state,
                observer_positions[k],
                observer_velocities[k],
            )
        )

    measured = (
        truth
        +
        DOPPLER_NOISE_STD_HZ
        *
        normalized_noise[
            :number_times,
            :number_observers,
        ]
    )

    return (
        truth,
        measured,
    )


# =============================================================================
# INITIAL BELIEF
# =============================================================================

def initial_belief(
    observer_positions,
):

    centroid = np.mean(
        observer_positions,
        axis=0,
    )

    mean = np.concatenate([
        centroid
        +
        INITIAL_POSITION_OFFSET_M,

        INITIAL_VELOCITY_MPS,
    ])

    covariance = np.diag([
        INITIAL_POSITION_STD_M**2,
        INITIAL_POSITION_STD_M**2,
        INITIAL_POSITION_STD_M**2,

        INITIAL_VELOCITY_STD_MPS**2,
        INITIAL_VELOCITY_STD_MPS**2,
        INITIAL_VELOCITY_STD_MPS**2,
    ])

    return (
        mean,
        covariance,
    )


# =============================================================================
# MATRIX UTILITIES
# =============================================================================

def symmetrize_psd(
    matrix,
):

    matrix = (
        0.5
        *
        (
            matrix
            +
            matrix.T
        )
    )

    values, vectors = (
        np.linalg.eigh(
            matrix
        )
    )

    values = np.maximum(
        values,
        EPS,
    )

    return (
        vectors
        @ np.diag(
            values
        )
        @ vectors.T
    )


def stable_inverse(
    matrix,
):

    try:

        return np.linalg.inv(
            matrix
        )

    except np.linalg.LinAlgError:

        return np.linalg.pinv(
            matrix
        )


# =============================================================================
# EXTENDED KALMAN FILTER
# =============================================================================

def run_ekf(
    time,
    observer_positions,
    observer_velocities,
    measurements,
):

    number_times = len(
        time
    )

    dt = float(
        np.median(
            np.diff(
                time
            )
        )
    )

    F = (
        state_transition_matrix(
            dt
        )
    )

    Q = (
        process_noise_covariance(
            dt,
            PROCESS_ACCEL_STD_MPS2,
        )
    )

    number_observers = (
        observer_positions.shape[1]
    )

    R = (
        DOPPLER_NOISE_STD_HZ**2
        *
        np.eye(
            number_observers
        )
    )

    (
        mean,
        covariance,
    ) = initial_belief(
        observer_positions[0]
    )

    estimates = np.zeros(
        (
            number_times,
            6,
        )
    )

    covariances = np.zeros(
        (
            number_times,
            6,
            6,
        )
    )

    predicted_covariances = (
        np.zeros_like(
            covariances
        )
    )

    nis = np.full(
        number_times,
        np.nan,
    )

    innovation_rmse = np.full(
        number_times,
        np.nan,
    )

    accepted = np.zeros(
        number_times,
        dtype=bool,
    )

    for k in range(
        number_times
    ):

        # =========================================================
        # PREDICTION
        # =========================================================

        if k > 0:

            mean_prediction = (
                F
                @ mean
            )

            covariance_prediction = (
                F
                @ covariance
                @ F.T
                +
                Q
            )

        else:

            mean_prediction = (
                mean.copy()
            )

            covariance_prediction = (
                covariance.copy()
            )

        covariance_prediction = (
            symmetrize_psd(
                covariance_prediction
            )
        )

        predicted_covariances[k] = (
            covariance_prediction
        )

        # =========================================================
        # MEASUREMENT PREDICTION
        # =========================================================

        z_prediction = (
            measurement_function(
                mean_prediction,
                observer_positions[k],
                observer_velocities[k],
            )
        )

        H = (
            measurement_jacobian(
                mean_prediction,
                observer_positions[k],
                observer_velocities[k],
            )
        )

        innovation = (
            measurements[k]
            -
            z_prediction
        )

        S = (
            H
            @ covariance_prediction
            @ H.T
            +
            R
        )

        S = (
            symmetrize_psd(
                S
            )
        )

        S_inverse = (
            stable_inverse(
                S
            )
        )

        nis[k] = float(
            innovation.T
            @ S_inverse
            @ innovation
        )

        innovation_rmse[k] = float(
            np.sqrt(
                np.mean(
                    innovation**2
                )
            )
        )

        accept = (
            not ENABLE_NIS_GATING
            or
            nis[k]
            <= NIS_GATE
        )

        # =========================================================
        # UPDATE
        # =========================================================

        if accept:

            K = (
                covariance_prediction
                @ H.T
                @ S_inverse
            )

            mean = (
                mean_prediction
                +
                K
                @ innovation
            )

            # Joseph covariance update.
            identity = np.eye(
                6
            )

            IKH = (
                identity
                -
                K
                @ H
            )

            covariance = (
                IKH
                @ covariance_prediction
                @ IKH.T
                +
                K
                @ R
                @ K.T
            )

            covariance = (
                symmetrize_psd(
                    covariance
                )
            )

            accepted[k] = (
                True
            )

        else:

            # Reject inconsistent measurement update.
            mean = (
                mean_prediction
            )

            covariance = (
                covariance_prediction
            )

        estimates[k] = (
            mean
        )

        covariances[k] = (
            covariance
        )

    return {
        "state_estimate":
            estimates,

        "covariance":
            covariances,

        "predicted_covariance":
            predicted_covariances,

        "nis":
            nis,

        "innovation_rmse_hz":
            innovation_rmse,

        "update_accepted":
            accepted,
    }


# =============================================================================
# UKF WEIGHTS
# =============================================================================

def ukf_weights(
    dimension,
):

    lam = (
        UKF_ALPHA**2
        *
        (
            dimension
            +
            UKF_KAPPA
        )
        -
        dimension
    )

    scale = (
        dimension
        +
        lam
    )

    wm = np.full(
        2 * dimension + 1,
        1.0
        /
        (
            2.0
            * scale
        ),
    )

    wc = (
        wm.copy()
    )

    wm[0] = (
        lam
        /
        scale
    )

    wc[0] = (
        lam
        /
        scale
        +
        (
            1.0
            -
            UKF_ALPHA**2
            +
            UKF_BETA
        )
    )

    return (
        lam,
        wm,
        wc,
    )


# =============================================================================
# SIGMA POINTS
# =============================================================================

def sigma_points(
    mean,
    covariance,
):

    dimension = len(
        mean
    )

    (
        lam,
        _,
        _,
    ) = ukf_weights(
        dimension
    )

    scale = (
        dimension
        +
        lam
    )

    covariance = (
        symmetrize_psd(
            covariance
        )
    )

    try:

        root = (
            np.linalg.cholesky(
                scale
                *
                (
                    covariance
                    +
                    EPS
                    * np.eye(
                        dimension
                    )
                )
            )
        )

    except np.linalg.LinAlgError:

        values, vectors = (
            np.linalg.eigh(
                covariance
            )
        )

        values = np.maximum(
            values,
            EPS,
        )

        root = (
            np.sqrt(
                scale
            )
            *
            vectors
            @ np.diag(
                np.sqrt(
                    values
                )
            )
        )

    points = np.zeros(
        (
            2 * dimension + 1,
            dimension,
        )
    )

    points[0] = (
        mean
    )

    for i in range(
        dimension
    ):

        points[
            i + 1
        ] = (
            mean
            +
            root[:, i]
        )

        points[
            dimension + i + 1
        ] = (
            mean
            -
            root[:, i]
        )

    return points


# =============================================================================
# UNSCENTED KALMAN FILTER
# =============================================================================

def run_ukf(
    time,
    observer_positions,
    observer_velocities,
    measurements,
):

    number_times = len(
        time
    )

    dt = float(
        np.median(
            np.diff(
                time
            )
        )
    )

    F = (
        state_transition_matrix(
            dt
        )
    )

    Q = (
        process_noise_covariance(
            dt,
            PROCESS_ACCEL_STD_MPS2,
        )
    )

    number_observers = (
        observer_positions.shape[1]
    )

    R = (
        DOPPLER_NOISE_STD_HZ**2
        *
        np.eye(
            number_observers
        )
    )

    (
        mean,
        covariance,
    ) = initial_belief(
        observer_positions[0]
    )

    dimension = len(
        mean
    )

    (
        _,
        wm,
        wc,
    ) = ukf_weights(
        dimension
    )

    estimates = np.zeros(
        (
            number_times,
            6,
        )
    )

    covariances = np.zeros(
        (
            number_times,
            6,
            6,
        )
    )

    predicted_covariances = (
        np.zeros_like(
            covariances
        )
    )

    nis = np.full(
        number_times,
        np.nan,
    )

    innovation_rmse = np.full(
        number_times,
        np.nan,
    )

    accepted = np.zeros(
        number_times,
        dtype=bool,
    )

    for k in range(
        number_times
    ):

        # =========================================================
        # PREDICTION
        # =========================================================

        if k > 0:

            points = (
                sigma_points(
                    mean,
                    covariance,
                )
            )

            propagated = (
                points
                @ F.T
            )

            mean_prediction = (
                np.sum(
                    wm[:, None]
                    *
                    propagated,
                    axis=0,
                )
            )

            covariance_prediction = (
                Q.copy()
            )

            for j in range(
                len(
                    propagated
                )
            ):

                dx = (
                    propagated[j]
                    -
                    mean_prediction
                )

                covariance_prediction += (
                    wc[j]
                    *
                    np.outer(
                        dx,
                        dx,
                    )
                )

        else:

            mean_prediction = (
                mean.copy()
            )

            covariance_prediction = (
                covariance.copy()
            )

        covariance_prediction = (
            symmetrize_psd(
                covariance_prediction
            )
        )

        predicted_covariances[k] = (
            covariance_prediction
        )

        # =========================================================
        # TRANSFORM SIGMA POINTS THROUGH DOPPLER MODEL
        # =========================================================

        points = (
            sigma_points(
                mean_prediction,
                covariance_prediction,
            )
        )

        measurement_points = (
            np.zeros(
                (
                    len(
                        points
                    ),
                    number_observers,
                )
            )
        )

        for j in range(
            len(
                points
            )
        ):

            measurement_points[j] = (
                measurement_function(
                    points[j],
                    observer_positions[k],
                    observer_velocities[k],
                )
            )

        z_prediction = np.sum(
            wm[:, None]
            *
            measurement_points,
            axis=0,
        )

        S = (
            R.copy()
        )

        cross_covariance = (
            np.zeros(
                (
                    6,
                    number_observers,
                )
            )
        )

        for j in range(
            len(
                points
            )
        ):

            dx = (
                points[j]
                -
                mean_prediction
            )

            dz = (
                measurement_points[j]
                -
                z_prediction
            )

            S += (
                wc[j]
                *
                np.outer(
                    dz,
                    dz,
                )
            )

            cross_covariance += (
                wc[j]
                *
                np.outer(
                    dx,
                    dz,
                )
            )

        S = (
            symmetrize_psd(
                S
            )
        )

        innovation = (
            measurements[k]
            -
            z_prediction
        )

        S_inverse = (
            stable_inverse(
                S
            )
        )

        nis[k] = float(
            innovation.T
            @ S_inverse
            @ innovation
        )

        innovation_rmse[k] = float(
            np.sqrt(
                np.mean(
                    innovation**2
                )
            )
        )

        accept = (
            not ENABLE_NIS_GATING
            or
            nis[k]
            <= NIS_GATE
        )

        # =========================================================
        # UPDATE
        # =========================================================

        if accept:

            K = (
                cross_covariance
                @ S_inverse
            )

            mean = (
                mean_prediction
                +
                K
                @ innovation
            )

            covariance = (
                covariance_prediction
                -
                K
                @ S
                @ K.T
            )

            covariance = (
                symmetrize_psd(
                    covariance
                )
            )

            accepted[k] = (
                True
            )

        else:

            mean = (
                mean_prediction
            )

            covariance = (
                covariance_prediction
            )

        estimates[k] = (
            mean
        )

        covariances[k] = (
            covariance
        )

    return {
        "state_estimate":
            estimates,

        "covariance":
            covariances,

        "predicted_covariance":
            predicted_covariances,

        "nis":
            nis,

        "innovation_rmse_hz":
            innovation_rmse,

        "update_accepted":
            accepted,
    }


# =============================================================================
# ERROR METRICS
# =============================================================================

def calculate_errors(
    estimate,
    true_positions,
    true_velocities,
):

    true_state = np.hstack([
        true_positions,
        true_velocities,
    ])

    error = (
        estimate
        -
        true_state
    )

    return {
        "state_error":
            error,

        "position_error_m":
            np.linalg.norm(
                error[:, :3],
                axis=1,
            ),

        "horizontal_error_m":
            np.linalg.norm(
                error[:, :2],
                axis=1,
            ),

        "vertical_error_m":
            np.abs(
                error[:, 2]
            ),

        "velocity_error_mps":
            np.linalg.norm(
                error[:, 3:],
                axis=1,
            ),
    }


def rmse(
    values,
):

    return float(
        np.sqrt(
            np.mean(
                values**2
            )
        )
    )


# =============================================================================
# CONSISTENCY METRICS
# =============================================================================

def calculate_nees(
    state_error,
    covariance,
):

    output = np.full(
        len(
            state_error
        ),
        np.nan,
    )

    for k in range(
        len(
            state_error
        )
    ):

        inverse = (
            stable_inverse(
                covariance[k]
            )
        )

        output[k] = float(
            state_error[k].T
            @ inverse
            @ state_error[k]
        )

    return output


def calculate_uncertainty(
    covariance,
):

    position_sigma = np.zeros(
        len(
            covariance
        )
    )

    velocity_sigma = np.zeros(
        len(
            covariance
        )
    )

    for k in range(
        len(
            covariance
        )
    ):

        position_sigma[k] = (
            np.sqrt(
                np.trace(
                    covariance[
                        k,
                        :3,
                        :3,
                    ]
                )
            )
        )

        velocity_sigma[k] = (
            np.sqrt(
                np.trace(
                    covariance[
                        k,
                        3:,
                        3:,
                    ]
                )
            )
        )

    return (
        position_sigma,
        velocity_sigma,
    )


# =============================================================================
# SUMMARY
# =============================================================================

def summarize(
    filter_result,
    errors,
):

    return {
        "rmse_3d_m":
            rmse(
                errors[
                    "position_error_m"
                ]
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
            float(
                np.percentile(
                    errors[
                        "position_error_m"
                    ],
                    95.0,
                )
            ),

        "update_acceptance":
            float(
                np.mean(
                    filter_result[
                        "update_accepted"
                    ]
                )
            ),

        "median_nis":
            float(
                np.nanmedian(
                    filter_result[
                        "nis"
                    ]
                )
            ),

        "median_innovation_rmse_hz":
            float(
                np.nanmedian(
                    filter_result[
                        "innovation_rmse_hz"
                    ]
                )
            ),
    }


# =============================================================================
# SAVE FILTER OUTPUT
# =============================================================================

def save_filter_output(
    case_name,
    filter_name,
    time,
    true_doppler,
    measured_doppler,
    filter_result,
    errors,
    nees,
    position_sigma,
    velocity_sigma,
):

    directory = (
        DATA_ROOT
        / case_name
    )

    directory.mkdir(
        parents=True,
        exist_ok=True,
    )

    path = (
        directory
        /
        f"{filter_name.lower()}.npz"
    )

    np.savez_compressed(
        path,

        time=time,

        doppler_true_hz=(
            true_doppler
        ),

        doppler_measured_hz=(
            measured_doppler
        ),

        state_estimate=(
            filter_result[
                "state_estimate"
            ]
        ),

        position_estimate=(
            filter_result[
                "state_estimate"
            ][:, :3]
        ),

        velocity_estimate=(
            filter_result[
                "state_estimate"
            ][:, 3:]
        ),

        covariance=(
            filter_result[
                "covariance"
            ]
        ),

        predicted_covariance=(
            filter_result[
                "predicted_covariance"
            ]
        ),

        nis=(
            filter_result[
                "nis"
            ]
        ),

        nees=(
            nees
        ),

        update_accepted=(
            filter_result[
                "update_accepted"
            ]
        ),

        innovation_rmse_hz=(
            filter_result[
                "innovation_rmse_hz"
            ]
        ),

        position_error_m=(
            errors[
                "position_error_m"
            ]
        ),

        horizontal_error_m=(
            errors[
                "horizontal_error_m"
            ]
        ),

        vertical_error_m=(
            errors[
                "vertical_error_m"
            ]
        ),

        velocity_error_mps=(
            errors[
                "velocity_error_mps"
            ]
        ),

        position_uncertainty_m=(
            position_sigma
        ),

        velocity_uncertainty_mps=(
            velocity_sigma
        ),
    )


# =============================================================================
# PLOTS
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


def plot_case(
    case_name,
    time,
    true_positions,
    results,
):

    # -----------------------------------------------------------------
    # Position error
    # -----------------------------------------------------------------

    fig, ax = plt.subplots()

    for name in FILTERS:

        ax.plot(
            time,
            results[
                name
            ][
                "errors"
            ][
                "position_error_m"
            ],
            label=name,
        )

    ax.set_title(
        f"{CASE_LABELS[case_name]} — "
        "Bayesian Position Error"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "3-D position error [m]"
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
        f"{case_name}_bayesian_position_error",
    )

    # -----------------------------------------------------------------
    # Horizontal error
    # -----------------------------------------------------------------

    fig, ax = plt.subplots()

    for name in FILTERS:

        ax.plot(
            time,
            results[
                name
            ][
                "errors"
            ][
                "horizontal_error_m"
            ],
            label=name,
        )

    ax.set_title(
        f"{CASE_LABELS[case_name]} — "
        "Horizontal Error"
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
        f"{case_name}_bayesian_horizontal_error",
    )

    # -----------------------------------------------------------------
    # Error vs predicted uncertainty
    # -----------------------------------------------------------------

    fig, ax = plt.subplots()

    for name in FILTERS:

        ax.plot(
            time,
            results[
                name
            ][
                "errors"
            ][
                "position_error_m"
            ],
            label=f"{name} error",
        )

        ax.plot(
            time,
            results[
                name
            ][
                "position_sigma"
            ],
            linestyle="--",
            label=f"{name} uncertainty",
        )

    ax.set_title(
        f"{CASE_LABELS[case_name]} — "
        "Error vs Estimated Uncertainty"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Position [m]"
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
        f"{case_name}_error_vs_uncertainty",
    )

    # -----------------------------------------------------------------
    # NIS
    # -----------------------------------------------------------------

    fig, ax = plt.subplots()

    for name in FILTERS:

        ax.plot(
            time,
            results[
                name
            ][
                "result"
            ][
                "nis"
            ],
            label=name,
        )

    if ENABLE_NIS_GATING:

        ax.axhline(
            NIS_GATE,
            linestyle="--",
            label="NIS gate",
        )

    ax.set_title(
        f"{CASE_LABELS[case_name]} — NIS"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Normalized innovation squared"
    )

    ax.set_yscale(
        "log"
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
        f"{case_name}_nis",
    )

    # -----------------------------------------------------------------
    # 3-D trajectories
    # -----------------------------------------------------------------

    fig = plt.figure(
        figsize=(
            8.0,
            6.5,
        )
    )

    ax = fig.add_subplot(
        111,
        projection="3d",
    )

    ax.plot(
        true_positions[:, 0],
        true_positions[:, 1],
        true_positions[:, 2],
        label="True spoofer",
    )

    for name in FILTERS:

        estimate = (
            results[
                name
            ][
                "result"
            ][
                "state_estimate"
            ][:, :3]
        )

        ax.plot(
            estimate[:, 0],
            estimate[:, 1],
            estimate[:, 2],
            linestyle="--",
            label=name,
        )

    ax.set_title(
        f"{CASE_LABELS[case_name]} — "
        "True vs Estimated Trajectory"
    )

    ax.set_xlabel(
        "x [m]"
    )

    ax.set_ylabel(
        "y [m]"
    )

    ax.set_zlabel(
        "z [m]"
    )

    ax.legend(
        frameon=False,
    )

    fig.tight_layout()

    save_figure(
        fig,
        f"{case_name}_bayesian_true_vs_estimated",
    )


# =============================================================================
# PRINT TABLE
# =============================================================================

def print_case_table(
    case_name,
    rows,
):

    print()
    print("=" * 120)

    print(
        f"{CASE_LABELS[case_name]} — "
        "BAYESIAN ESTIMATOR COMPARISON"
    )

    print("=" * 120)

    print(
        f"{'Filter':<10}"
        f"{'RMSE [m]':>13}"
        f"{'H [m]':>12}"
        f"{'V [m]':>12}"
        f"{'Vel [m/s]':>14}"
        f"{'P95 [m]':>13}"
        f"{'Accept':>11}"
        f"{'Median NIS':>14}"
        f"{'Innov [Hz]':>13}"
    )

    print("-" * 120)

    for row in rows:

        print(
            f"{row['filter']:<10}"
            f"{row['rmse_3d_m']:13.2f}"
            f"{row['rmse_horizontal_m']:12.2f}"
            f"{row['rmse_vertical_m']:12.2f}"
            f"{row['velocity_rmse_mps']:14.3f}"
            f"{row['p95_position_error_m']:13.2f}"
            f"{100 * row['update_acceptance']:10.1f}%"
            f"{row['median_nis']:14.3f}"
            f"{row['median_innovation_rmse_hz']:13.3f}"
        )


# =============================================================================
# SAVE SUMMARY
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
        "bayesian_estimator_summary.csv"
    )

    fields = [
        "case",
        "filter",
        "rmse_3d_m",
        "rmse_horizontal_m",
        "rmse_vertical_m",
        "velocity_rmse_mps",
        "p95_position_error_m",
        "update_acceptance",
        "median_nis",
        "median_innovation_rmse_hz",
    ]

    with path.open(
        "w",
        encoding="utf-8",
        newline="",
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
# MAIN
# =============================================================================

def main():

    configure_style()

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
        "BAYESIAN DOPPLER ESTIMATOR REPLAY"
    )

    print("=" * 100)

    print(
        f"Doppler noise       : "
        f"{DOPPLER_NOISE_STD_HZ:.2f} Hz"
    )

    print(
        f"Process accel std   : "
        f"{PROCESS_ACCEL_STD_MPS2:.2f} m/s^2"
    )

    print(
        f"Initial pos std     : "
        f"{INITIAL_POSITION_STD_M:.1f} m"
    )

    print(
        f"Initial vel std     : "
        f"{INITIAL_VELOCITY_STD_MPS:.1f} m/s"
    )

    print(
        f"NIS gating          : "
        f"{ENABLE_NIS_GATING}"
    )

    print(
        f"NIS gate            : "
        f"{NIS_GATE:.2f}"
    )

    print()
    print(
        "Existing game trajectories are reused."
    )

    # -----------------------------------------------------------------
    # Common measurement noise
    # -----------------------------------------------------------------

    first_data = (
        load_case(
            CASES[0]
        )
    )

    first_time = (
        get_array(
            first_data,
            [
                "time",
            ],
        )
    )

    first_observers = (
        get_array(
            first_data,
            [
                "observer_positions",
            ],
        )
    )

    noise_rng = (
        np.random.default_rng(
            MEASUREMENT_NOISE_SEED
        )
    )

    normalized_noise = (
        noise_rng.normal(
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
    # Run cases
    # -----------------------------------------------------------------

    for case_name in CASES:

        print()
        print(
            f"Processing "
            f"{CASE_LABELS[case_name]}..."
        )

        data = (
            load_case(
                case_name
            )
        )

        time = (
            get_array(
                data,
                [
                    "time",
                ],
            )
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

        true_positions = (
            get_array(
                data,
                [
                    "spoofer_positions",
                    "spoofer_position",
                ],
            )
        )

        true_velocities = (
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
            true_positions,
            true_velocities,
            observer_positions,
            observer_velocities,
            normalized_noise,
        )

        case_results = {}

        case_rows = []

        # =============================================================
        # EKF
        # =============================================================

        ekf = run_ekf(
            time,
            observer_positions,
            observer_velocities,
            measured_doppler,
        )

        ekf_errors = (
            calculate_errors(
                ekf[
                    "state_estimate"
                ],
                true_positions,
                true_velocities,
            )
        )

        (
            ekf_position_sigma,
            ekf_velocity_sigma,
        ) = calculate_uncertainty(
            ekf[
                "covariance"
            ]
        )

        ekf_nees = (
            calculate_nees(
                ekf_errors[
                    "state_error"
                ],
                ekf[
                    "covariance"
                ],
            )
        )

        ekf_summary = (
            summarize(
                ekf,
                ekf_errors,
            )
        )

        ekf_row = {
            "case":
                case_name,

            "filter":
                "EKF",

            **ekf_summary,
        }

        summary_rows.append(
            ekf_row
        )

        case_rows.append(
            ekf_row
        )

        case_results[
            "EKF"
        ] = {
            "result":
                ekf,

            "errors":
                ekf_errors,

            "position_sigma":
                ekf_position_sigma,

            "velocity_sigma":
                ekf_velocity_sigma,
        }

        save_filter_output(
            case_name,
            "EKF",
            time,
            true_doppler,
            measured_doppler,
            ekf,
            ekf_errors,
            ekf_nees,
            ekf_position_sigma,
            ekf_velocity_sigma,
        )

        # =============================================================
        # UKF
        # =============================================================

        ukf = run_ukf(
            time,
            observer_positions,
            observer_velocities,
            measured_doppler,
        )

        ukf_errors = (
            calculate_errors(
                ukf[
                    "state_estimate"
                ],
                true_positions,
                true_velocities,
            )
        )

        (
            ukf_position_sigma,
            ukf_velocity_sigma,
        ) = calculate_uncertainty(
            ukf[
                "covariance"
            ]
        )

        ukf_nees = (
            calculate_nees(
                ukf_errors[
                    "state_error"
                ],
                ukf[
                    "covariance"
                ],
            )
        )

        ukf_summary = (
            summarize(
                ukf,
                ukf_errors,
            )
        )

        ukf_row = {
            "case":
                case_name,

            "filter":
                "UKF",

            **ukf_summary,
        }

        summary_rows.append(
            ukf_row
        )

        case_rows.append(
            ukf_row
        )

        case_results[
            "UKF"
        ] = {
            "result":
                ukf,

            "errors":
                ukf_errors,

            "position_sigma":
                ukf_position_sigma,

            "velocity_sigma":
                ukf_velocity_sigma,
        }

        save_filter_output(
            case_name,
            "UKF",
            time,
            true_doppler,
            measured_doppler,
            ukf,
            ukf_errors,
            ukf_nees,
            ukf_position_sigma,
            ukf_velocity_sigma,
        )

        print_case_table(
            case_name,
            case_rows,
        )

        plot_case(
            case_name,
            time,
            true_positions,
            case_results,
        )

    # -----------------------------------------------------------------
    # Save summary
    # -----------------------------------------------------------------

    summary_path = (
        save_summary(
            summary_rows
        )
    )

    settings = {
        "carrier_frequency_hz":
            CARRIER_FREQUENCY_HZ,

        "doppler_noise_std_hz":
            DOPPLER_NOISE_STD_HZ,

        "process_accel_std_mps2":
            PROCESS_ACCEL_STD_MPS2,

        "initial_position_std_m":
            INITIAL_POSITION_STD_M,

        "initial_velocity_std_mps":
            INITIAL_VELOCITY_STD_MPS,

        "nis_gate":
            NIS_GATE,

        "ukf_alpha":
            UKF_ALPHA,

        "ukf_beta":
            UKF_BETA,

        "ukf_kappa":
            UKF_KAPPA,
    }

    with (
        OUTPUT_ROOT
        /
        "settings.json"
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
        "BAYESIAN ESTIMATOR REPLAY COMPLETE"
    )

    print("=" * 100)

    print(
        f"Summary: {summary_path}"
    )

    print(
        f"Figures: {FIGURES_ROOT}"
    )

    print(
        f"Data   : {DATA_ROOT}"
    )


if __name__ == "__main__":
    main()