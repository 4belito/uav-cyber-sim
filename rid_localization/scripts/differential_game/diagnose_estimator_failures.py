from __future__ import annotations

import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


# =============================================================================
# Paths
# =============================================================================

PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[2]
)

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
    / "doppler"
    / "differential_game"
)

RUNS_ROOT = (
    RESULTS_ROOT
    / "runs"
)

DIAGNOSTICS_ROOT = (
    RESULTS_ROOT
    / "diagnostics"
)


# =============================================================================
# Cases
# =============================================================================

CASES = [
    "random_random",
    "optimal_observers",
    "optimal_spoofer",
    "zero_sum",
]

LABELS = {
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
# Estimator / Doppler parameters
# =============================================================================

# IMPORTANT:
# Match this to the sliding-window length used by your estimator.
WINDOW_S = 8.0

DOPPLER_NOISE_STD_HZ = 1.0

CARRIER_FREQUENCY_HZ = 2.437e9

C_LIGHT_MPS = 299_792_458.0

WAVELENGTH_M = (
    C_LIGHT_MPS
    / CARRIER_FREQUENCY_HZ
)

FIM_REGULARIZATION = 1.0e-9


# =============================================================================
# Thresholds used ONLY to flag suspicious regions
#
# These are diagnostic thresholds, not claims that these values are
# universally correct.
# =============================================================================

CONDITION_WARNING = 1.0e6

SIGMA_MIN_WARNING = 1.0e-3

LAMBDA_MIN_WARNING = 1.0e-6

POSITION_JUMP_WARNING_M = 250.0

CV_MISMATCH_WARNING_M = 100.0

ERROR_WARNING_M = 500.0


# =============================================================================
# Plot configuration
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
# File loading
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
            f"Missing saved trajectory:\n{path}"
        )

    return np.load(
        path,
        allow_pickle=False,
    )


# =============================================================================
# Utility for flexible key names
# =============================================================================

def get_array(
    data,
    possible_keys,
    required=True,
):

    for key in possible_keys:

        if key in data.files:

            return np.asarray(
                data[key],
                dtype=float,
            )

    if required:

        raise KeyError(
            "Could not find any of these keys:\n"
            f"{possible_keys}\n\n"
            "Available keys are:\n"
            f"{data.files}"
        )

    return None


# =============================================================================
# Instantaneous Doppler Jacobian
# =============================================================================

def doppler_jacobian_instantaneous(
    target_position: np.ndarray,
    target_velocity: np.ndarray,
    observer_position: np.ndarray,
    observer_velocity: np.ndarray,
) -> np.ndarray:
    """
    Compute

        H = dh / d[p_s, v_s]

    for one observer and one instantaneous Doppler measurement.

    Doppler model:

        h =
        -(1/lambda)
        (v_s - v_o)^T e

    where

        e =
        (p_s - p_o)
        / ||p_s - p_o||.

    Returns
    -------
    H : ndarray, shape (6,)
    """

    r = (
        target_position
        - observer_position
    )

    rho = float(
        np.linalg.norm(
            r
        )
    )

    rho = max(
        rho,
        1.0e-10,
    )

    e = (
        r / rho
    )

    q = (
        target_velocity
        - observer_velocity
    )

    projection = (
        np.eye(3)
        -
        np.outer(
            e,
            e,
        )
    )

    # -------------------------------------------------------------
    # Position derivative
    #
    # h = -(1/lambda) q^T e
    #
    # de/dp =
    # (I - ee^T) / rho
    # -------------------------------------------------------------

    dh_dp = (
        -(1.0 / WAVELENGTH_M)
        *
        (
            projection
            @ q
        )
        / rho
    )

    # -------------------------------------------------------------
    # Velocity derivative
    # -------------------------------------------------------------

    dh_dv = (
        -(1.0 / WAVELENGTH_M)
        * e
    )

    return np.concatenate([
        dh_dp,
        dh_dv,
    ])


# =============================================================================
# Estimator-matched sliding-window Jacobian
# =============================================================================

def build_window_jacobian(
    time: np.ndarray,
    observer_positions: np.ndarray,
    observer_velocities: np.ndarray,
    true_target_positions: np.ndarray,
    true_target_velocities: np.ndarray,
    current_index: int,
    window_steps: int,
) -> np.ndarray:
    """
    Construct the residual Jacobian corresponding to the constant-
    velocity sliding-window NLS model.

    The unknown state at current time t_k is

        theta_k = [p_k, v_k].

    Under the estimator's constant-velocity assumption,

        p(t_j)
        =
        p_k
        -
        v_k (t_k - t_j),

        v(t_j)
        =
        v_k.

    Therefore

        d h_j / d p_k
        =
        h_p,

    while

        d h_j / d v_k
        =
        h_v
        -
        Delta_t_j h_p.

    This is NOT the same as simply stacking instantaneous H_i.
    It is the Jacobian of the actual temporal NLS parameterization.
    """

    start_index = max(
        0,
        current_index
        - window_steps
        + 1,
    )

    current_time = (
        time[current_index]
    )

    current_position = (
        true_target_positions[
            current_index
        ]
    )

    current_velocity = (
        true_target_velocities[
            current_index
        ]
    )

    rows = []

    for j in range(
        start_index,
        current_index + 1,
    ):

        delta_t_back = (
            current_time
            - time[j]
        )

        # ---------------------------------------------------------
        # Target position predicted by the estimator's local
        # constant-velocity model.
        # ---------------------------------------------------------

        target_position_cv = (
            current_position
            -
            current_velocity
            * delta_t_back
        )

        target_velocity_cv = (
            current_velocity
        )

        num_observers = (
            observer_positions.shape[1]
        )

        for observer in range(
            num_observers
        ):

            H = (
                doppler_jacobian_instantaneous(
                    target_position=(
                        target_position_cv
                    ),

                    target_velocity=(
                        target_velocity_cv
                    ),

                    observer_position=(
                        observer_positions[
                            j,
                            observer,
                        ]
                    ),

                    observer_velocity=(
                        observer_velocities[
                            j,
                            observer,
                        ]
                    ),
                )
            )

            H_p = H[:3]

            H_v = H[3:]

            # -----------------------------------------------------
            # Chain rule for the temporal constant-velocity model.
            # -----------------------------------------------------

            H_window = np.concatenate([
                H_p,

                (
                    H_v
                    -
                    delta_t_back
                    * H_p
                ),
            ])

            # Whiten using Doppler noise standard deviation.
            H_window = (
                H_window
                /
                max(
                    DOPPLER_NOISE_STD_HZ,
                    1.0e-12,
                )
            )

            rows.append(
                H_window
            )

    return np.asarray(
        rows,
        dtype=float,
    )


# =============================================================================
# Constant-velocity model mismatch
# =============================================================================

def compute_cv_model_mismatch(
    time: np.ndarray,
    target_positions: np.ndarray,
    target_velocities: np.ndarray,
    current_index: int,
    window_steps: int,
):
    """
    Quantify how badly the true spoofer trajectory violates the
    estimator's constant-velocity assumption over the current
    estimation window.
    """

    start_index = max(
        0,
        current_index
        - window_steps
        + 1,
    )

    current_time = (
        time[current_index]
    )

    current_position = (
        target_positions[
            current_index
        ]
    )

    current_velocity = (
        target_velocities[
            current_index
        ]
    )

    position_errors = []

    velocity_errors = []

    for j in range(
        start_index,
        current_index + 1,
    ):

        delta_t_back = (
            current_time
            - time[j]
        )

        predicted_position = (
            current_position
            -
            current_velocity
            * delta_t_back
        )

        predicted_velocity = (
            current_velocity
        )

        position_errors.append(
            np.linalg.norm(
                predicted_position
                -
                target_positions[j]
            )
        )

        velocity_errors.append(
            np.linalg.norm(
                predicted_velocity
                -
                target_velocities[j]
            )
        )

    position_rms = float(
        np.sqrt(
            np.mean(
                np.square(
                    position_errors
                )
            )
        )
    )

    velocity_rms = float(
        np.sqrt(
            np.mean(
                np.square(
                    velocity_errors
                )
            )
        )
    )

    return (
        position_rms,
        velocity_rms,
    )


# =============================================================================
# Diagnostics
# =============================================================================

def compute_diagnostics(
    data,
):

    time = get_array(
        data,
        [
            "time",
        ],
    )

    observer_positions = get_array(
        data,
        [
            "observer_positions",
        ],
    )

    observer_velocities = get_array(
        data,
        [
            "observer_velocities",
        ],
    )

    true_positions = get_array(
        data,
        [
            "spoofer_positions",
            "spoofer_position",
        ],
    )

    true_velocities = get_array(
        data,
        [
            "spoofer_velocities",
            "spoofer_velocity",
        ],
    )

    estimated_positions = get_array(
        data,
        [
            "spoofer_position_estimate",
        ],
        required=False,
    )

    horizontal_error = get_array(
        data,
        [
            "horizontal_error_m",
        ],
        required=False,
    )

    residual_rmse = get_array(
        data,
        [
            "estimator_residual_rmse_hz",
        ],
        required=False,
    )

    estimator_condition = get_array(
        data,
        [
            "estimator_condition_number",
        ],
        required=False,
    )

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

    window_logdet = np.full(
        n,
        np.nan,
    )

    window_lambda_min = np.full(
        n,
        np.nan,
    )

    window_lambda_max = np.full(
        n,
        np.nan,
    )

    window_condition = np.full(
        n,
        np.nan,
    )

    sigma_min = np.full(
        n,
        np.nan,
    )

    sigma_max = np.full(
        n,
        np.nan,
    )

    cv_position_mismatch = np.full(
        n,
        np.nan,
    )

    cv_velocity_mismatch = np.full(
        n,
        np.nan,
    )

    estimate_jump = np.full(
        n,
        np.nan,
    )

    # -------------------------------------------------------------
    # Window diagnostics
    # -------------------------------------------------------------

    for k in range(
        n
    ):

        start_index = max(
            0,
            k
            - window_steps
            + 1,
        )

        num_window_samples = (
            k
            - start_index
            + 1
        )

        # Need more than one temporal sample.
        if num_window_samples < 2:

            continue

        G = build_window_jacobian(
            time=time,

            observer_positions=(
                observer_positions
            ),

            observer_velocities=(
                observer_velocities
            ),

            true_target_positions=(
                true_positions
            ),

            true_target_velocities=(
                true_velocities
            ),

            current_index=k,

            window_steps=(
                window_steps
            ),
        )

        if (
            G.ndim != 2
            or G.shape[0] < 6
        ):

            continue

        # ---------------------------------------------------------
        # Singular values of NLS Jacobian
        # ---------------------------------------------------------

        try:

            singular_values = (
                np.linalg.svd(
                    G,
                    compute_uv=False,
                )
            )

        except np.linalg.LinAlgError:

            continue

        sigma_max[k] = (
            singular_values[0]
        )

        sigma_min[k] = (
            singular_values[-1]
        )

        # ---------------------------------------------------------
        # FIM / Gauss-Newton normal matrix
        # ---------------------------------------------------------

        J_window = (
            G.T
            @ G
        )

        J_window = (
            0.5
            *
            (
                J_window
                +
                J_window.T
            )
        )

        eigenvalues = (
            np.linalg.eigvalsh(
                J_window
            )
        )

        eigenvalues = np.maximum(
            eigenvalues,
            0.0,
        )

        window_lambda_min[k] = (
            eigenvalues[0]
        )

        window_lambda_max[k] = (
            eigenvalues[-1]
        )

        # ---------------------------------------------------------
        # Condition number
        # ---------------------------------------------------------

        if (
            sigma_min[k]
            >
            1.0e-14
        ):

            window_condition[k] = (
                sigma_max[k]
                /
                sigma_min[k]
            )

        else:

            window_condition[k] = (
                np.inf
            )

        # ---------------------------------------------------------
        # Regularized log determinant
        # ---------------------------------------------------------

        regularized = (
            J_window
            +
            FIM_REGULARIZATION
            * np.eye(6)
        )

        sign, value = (
            np.linalg.slogdet(
                regularized
            )
        )

        if sign > 0:

            window_logdet[k] = (
                value
            )

        # ---------------------------------------------------------
        # Motion-model mismatch
        # ---------------------------------------------------------

        (
            cv_position_mismatch[k],
            cv_velocity_mismatch[k],
        ) = compute_cv_model_mismatch(
            time=time,

            target_positions=(
                true_positions
            ),

            target_velocities=(
                true_velocities
            ),

            current_index=k,

            window_steps=(
                window_steps
            ),
        )

    # -------------------------------------------------------------
    # Estimated-position jump
    # -------------------------------------------------------------

    if estimated_positions is not None:

        valid_estimate = np.all(
            np.isfinite(
                estimated_positions
            ),
            axis=1,
        )

        for k in range(
            1,
            n,
        ):

            if (
                valid_estimate[k]
                and valid_estimate[k - 1]
            ):

                estimate_jump[k] = (
                    np.linalg.norm(
                        estimated_positions[k]
                        -
                        estimated_positions[
                            k - 1
                        ]
                    )
                )

    # -------------------------------------------------------------
    # Fallback arrays if old saved run lacks some diagnostics
    # -------------------------------------------------------------

    if horizontal_error is None:

        horizontal_error = np.full(
            n,
            np.nan,
        )

    if residual_rmse is None:

        residual_rmse = np.full(
            n,
            np.nan,
        )

    if estimator_condition is None:

        estimator_condition = np.full(
            n,
            np.nan,
        )

    return {
        "time":
            time,

        "horizontal_error":
            horizontal_error,

        "residual_rmse":
            residual_rmse,

        "estimator_condition":
            estimator_condition,

        "window_logdet":
            window_logdet,

        "window_lambda_min":
            window_lambda_min,

        "window_lambda_max":
            window_lambda_max,

        "window_condition":
            window_condition,

        "sigma_min":
            sigma_min,

        "sigma_max":
            sigma_max,

        "cv_position_mismatch":
            cv_position_mismatch,

        "cv_velocity_mismatch":
            cv_velocity_mismatch,

        "estimate_jump":
            estimate_jump,
    }


# =============================================================================
# Save diagnostics
# =============================================================================

def save_diagnostics_csv(
    case_name: str,
    diagnostics: dict,
):

    DIAGNOSTICS_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    path = (
        DIAGNOSTICS_ROOT
        / f"{case_name}_diagnostics.csv"
    )

    fields = [
        "time_s",
        "horizontal_error_m",
        "window_logdet",
        "window_lambda_min",
        "window_lambda_max",
        "window_condition_number",
        "jacobian_sigma_min",
        "jacobian_sigma_max",
        "estimator_condition_number",
        "estimator_residual_rmse_hz",
        "cv_position_mismatch_m",
        "cv_velocity_mismatch_mps",
        "estimate_position_jump_m",
    ]

    with path.open(
        "w",
        encoding="utf-8",
        newline="",
    ) as file:

        writer = csv.writer(
            file
        )

        writer.writerow(
            fields
        )

        n = len(
            diagnostics["time"]
        )

        for k in range(
            n
        ):

            writer.writerow([
                diagnostics[
                    "time"
                ][k],

                diagnostics[
                    "horizontal_error"
                ][k],

                diagnostics[
                    "window_logdet"
                ][k],

                diagnostics[
                    "window_lambda_min"
                ][k],

                diagnostics[
                    "window_lambda_max"
                ][k],

                diagnostics[
                    "window_condition"
                ][k],

                diagnostics[
                    "sigma_min"
                ][k],

                diagnostics[
                    "sigma_max"
                ][k],

                diagnostics[
                    "estimator_condition"
                ][k],

                diagnostics[
                    "residual_rmse"
                ][k],

                diagnostics[
                    "cv_position_mismatch"
                ][k],

                diagnostics[
                    "cv_velocity_mismatch"
                ][k],

                diagnostics[
                    "estimate_jump"
                ][k],
            ])

    return path


# =============================================================================
# Console report
# =============================================================================

def print_worst_events(
    case_name: str,
    diagnostics: dict,
    count: int = 10,
):

    time = (
        diagnostics["time"]
    )

    error = (
        diagnostics[
            "horizontal_error"
        ]
    )

    valid = np.where(
        np.isfinite(
            error
        )
    )[0]

    if valid.size == 0:

        print(
            f"\n{LABELS[case_name]}: "
            "no valid horizontal-error samples."
        )

        return

    order = valid[
        np.argsort(
            error[valid]
        )[::-1]
    ]

    order = order[
        :count
    ]

    print()
    print("=" * 150)

    print(
        f"{LABELS[case_name]} "
        "— WORST LOCALIZATION EVENTS"
    )

    print("=" * 150)

    print(
        f"{'t [s]':>7}"
        f"{'H err [m]':>13}"
        f"{'lambda_min':>15}"
        f"{'sigma_min':>14}"
        f"{'cond(G)':>14}"
        f"{'resid [Hz]':>13}"
        f"{'CV pos mis [m]':>17}"
        f"{'CV vel mis':>13}"
        f"{'est jump [m]':>15}"
    )

    print("-" * 150)

    for k in order:

        print(
            f"{time[k]:7.2f}"
            f"{error[k]:13.2f}"
            f"{diagnostics['window_lambda_min'][k]:15.3e}"
            f"{diagnostics['sigma_min'][k]:14.3e}"
            f"{diagnostics['window_condition'][k]:14.3e}"
            f"{diagnostics['residual_rmse'][k]:13.3f}"
            f"{diagnostics['cv_position_mismatch'][k]:17.2f}"
            f"{diagnostics['cv_velocity_mismatch'][k]:13.2f}"
            f"{diagnostics['estimate_jump'][k]:15.2f}"
        )


# =============================================================================
# Event classification
# =============================================================================

def classify_failures(
    case_name: str,
    diagnostics: dict,
):

    error = (
        diagnostics[
            "horizontal_error"
        ]
    )

    sigma_min = (
        diagnostics[
            "sigma_min"
        ]
    )

    lambda_min = (
        diagnostics[
            "window_lambda_min"
        ]
    )

    condition = (
        diagnostics[
            "window_condition"
        ]
    )

    residual = (
        diagnostics[
            "residual_rmse"
        ]
    )

    mismatch = (
        diagnostics[
            "cv_position_mismatch"
        ]
    )

    jump = (
        diagnostics[
            "estimate_jump"
        ]
    )

    bad_error = (
        error
        >
        ERROR_WARNING_M
    )

    poor_observability = (
        (
            sigma_min
            <
            SIGMA_MIN_WARNING
        )
        |
        (
            lambda_min
            <
            LAMBDA_MIN_WARNING
        )
        |
        (
            condition
            >
            CONDITION_WARNING
        )
    )

    motion_mismatch = (
        mismatch
        >
        CV_MISMATCH_WARNING_M
    )

    branch_jump = (
        jump
        >
        POSITION_JUMP_WARNING_M
    )

    low_residual_wrong_state = (
        bad_error
        &
        np.isfinite(
            residual
        )
        &
        (
            residual
            <
            2.0
            * DOPPLER_NOISE_STD_HZ
        )
    )

    print()
    print(
        f"{LABELS[case_name]} "
        "— FAILURE COUNTS"
    )

    print("-" * 70)

    print(
        "Large-error samples                  :",
        int(
            np.nansum(
                bad_error
            )
        ),
    )

    print(
        "Large error + poor observability     :",
        int(
            np.nansum(
                bad_error
                &
                poor_observability
            )
        ),
    )

    print(
        "Large error + CV model mismatch      :",
        int(
            np.nansum(
                bad_error
                &
                motion_mismatch
            )
        ),
    )

    print(
        "Large error + estimator branch jump  :",
        int(
            np.nansum(
                bad_error
                &
                branch_jump
            )
        ),
    )

    print(
        "Large error + small Doppler residual :",
        int(
            np.nansum(
                low_residual_wrong_state
            )
        ),
    )


# =============================================================================
# Figure helpers
# =============================================================================

def save_figure(
    fig,
    name: str,
):

    DIAGNOSTICS_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    fig.savefig(
        DIAGNOSTICS_ROOT
        / f"{name}.png",
        dpi=300,
        bbox_inches="tight",
    )

    fig.savefig(
        DIAGNOSTICS_ROOT
        / f"{name}.pdf",
        bbox_inches="tight",
    )

    plt.close(
        fig
    )


# =============================================================================
# Per-case diagnostic figure
# =============================================================================

def plot_case_diagnostics(
    case_name: str,
    data,
    diagnostics: dict,
):

    time = (
        diagnostics["time"]
    )

    spoofer_controls = get_array(
        data,
        [
            "spoofer_controls",
        ],
    )

    spoofer_acceleration = (
        np.linalg.norm(
            spoofer_controls,
            axis=1,
        )
    )

    control_time = (
        time[
            :len(
                spoofer_acceleration
            )
        ]
    )

    fig, axes = plt.subplots(
        3,
        2,
        figsize=(
            12.8,
            9.0,
        ),
    )

    # -------------------------------------------------------------
    # Error
    # -------------------------------------------------------------

    ax = axes[0, 0]

    ax.plot(
        time,
        diagnostics[
            "horizontal_error"
        ],
    )

    ax.set_title(
        "Horizontal Localization Error"
    )

    ax.set_ylabel(
        "Error [m]"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    # -------------------------------------------------------------
    # Window lambda min
    # -------------------------------------------------------------

    ax = axes[0, 1]

    ax.semilogy(
        time,
        np.maximum(
            diagnostics[
                "window_lambda_min"
            ],
            1.0e-14,
        ),
    )

    ax.set_title(
        f"{WINDOW_S:.0f}-s Window FIM: "
        "Weakest Direction"
    )

    ax.set_ylabel(
        r"$\lambda_{\min}(J_W)$"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    # -------------------------------------------------------------
    # Sigma min
    # -------------------------------------------------------------

    ax = axes[1, 0]

    ax.semilogy(
        time,
        np.maximum(
            diagnostics[
                "sigma_min"
            ],
            1.0e-14,
        ),
    )

    ax.set_title(
        "NLS Jacobian Smallest Singular Value"
    )

    ax.set_ylabel(
        r"$\sigma_{\min}(G)$"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    # -------------------------------------------------------------
    # Condition number
    # -------------------------------------------------------------

    ax = axes[1, 1]

    ax.semilogy(
        time,
        np.maximum(
            diagnostics[
                "window_condition"
            ],
            1.0,
        ),
        label="Recomputed window",
    )

    estimator_condition = (
        diagnostics[
            "estimator_condition"
        ]
    )

    if np.any(
        np.isfinite(
            estimator_condition
        )
    ):

        ax.semilogy(
            time,
            np.maximum(
                estimator_condition,
                1.0,
            ),
            label="Estimator reported",
        )

    ax.axhline(
        CONDITION_WARNING,
        linestyle="--",
        alpha=0.6,
        label="warning threshold",
    )

    ax.set_title(
        "NLS Jacobian Conditioning"
    )

    ax.set_ylabel(
        "Condition number"
    )

    ax.legend(
        frameon=False,
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    # -------------------------------------------------------------
    # Residual
    # -------------------------------------------------------------

    ax = axes[2, 0]

    ax.plot(
        time,
        diagnostics[
            "residual_rmse"
        ],
    )

    ax.axhline(
        DOPPLER_NOISE_STD_HZ,
        linestyle="--",
        alpha=0.6,
        label=r"$\sigma_f$",
    )

    ax.set_title(
        "Estimator Measurement Fit"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Residual RMSE [Hz]"
    )

    ax.legend(
        frameon=False,
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    # -------------------------------------------------------------
    # Model mismatch + acceleration
    # -------------------------------------------------------------

    ax = axes[2, 1]

    ax.plot(
        time,
        diagnostics[
            "cv_position_mismatch"
        ],
        label="CV position mismatch",
    )

    ax.set_title(
        "Target Motion-Model Mismatch"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "CV position RMS mismatch [m]"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    ax2 = ax.twinx()

    ax2.plot(
        control_time,
        spoofer_acceleration,
        alpha=0.65,
        label="Spoofer acceleration",
    )

    ax2.set_ylabel(
        r"$\|\mathbf{a}_s\|$ [m/s$^2$]"
    )

    fig.suptitle(
        f"{LABELS[case_name]} — "
        "Localization Failure Diagnostics",
        fontsize=16,
    )

    fig.tight_layout(
        rect=[
            0,
            0,
            1,
            0.97,
        ]
    )

    save_figure(
        fig,
        f"{case_name}_estimator_diagnostics",
    )


# =============================================================================
# Cross-case figures
# =============================================================================

def plot_cross_case(
    results: dict,
):

    # -------------------------------------------------------------
    # Horizontal error
    # -------------------------------------------------------------

    fig, ax = plt.subplots()

    for (
        case_name,
        diagnostics,
    ) in results.items():

        ax.plot(
            diagnostics[
                "time"
            ],

            diagnostics[
                "horizontal_error"
            ],

            label=(
                LABELS[
                    case_name
                ]
            ),
        )

    ax.set_title(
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
        "diagnostic_horizontal_error",
    )

    # -------------------------------------------------------------
    # Window lambda min
    # -------------------------------------------------------------

    fig, ax = plt.subplots()

    for (
        case_name,
        diagnostics,
    ) in results.items():

        ax.semilogy(
            diagnostics[
                "time"
            ],

            np.maximum(
                diagnostics[
                    "window_lambda_min"
                ],
                1.0e-14,
            ),

            label=(
                LABELS[
                    case_name
                ]
            ),
        )

    ax.set_title(
        f"Estimator-Matched {WINDOW_S:.0f}-s "
        "Window Observability"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        r"$\lambda_{\min}(J_W)$"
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
        "diagnostic_window_lambda_min",
    )

    # -------------------------------------------------------------
    # Smallest singular value
    # -------------------------------------------------------------

    fig, ax = plt.subplots()

    for (
        case_name,
        diagnostics,
    ) in results.items():

        ax.semilogy(
            diagnostics[
                "time"
            ],

            np.maximum(
                diagnostics[
                    "sigma_min"
                ],
                1.0e-14,
            ),

            label=(
                LABELS[
                    case_name
                ]
            ),
        )

    ax.set_title(
        "NLS Jacobian Weakest Singular Direction"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        r"$\sigma_{\min}(G)$"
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
        "diagnostic_sigma_min",
    )

    # -------------------------------------------------------------
    # CV mismatch
    # -------------------------------------------------------------

    fig, ax = plt.subplots()

    for (
        case_name,
        diagnostics,
    ) in results.items():

        ax.plot(
            diagnostics[
                "time"
            ],

            diagnostics[
                "cv_position_mismatch"
            ],

            label=(
                LABELS[
                    case_name
                ]
            ),
        )

    ax.set_title(
        f"Constant-Velocity Model Mismatch "
        f"Over {WINDOW_S:.0f}-s Window"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Position-model RMS mismatch [m]"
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
        "diagnostic_cv_model_mismatch",
    )

    # -------------------------------------------------------------
    # Estimate jump
    # -------------------------------------------------------------

    fig, ax = plt.subplots()

    for (
        case_name,
        diagnostics,
    ) in results.items():

        ax.plot(
            diagnostics[
                "time"
            ],

            diagnostics[
                "estimate_jump"
            ],

            label=(
                LABELS[
                    case_name
                ]
            ),
        )

    ax.axhline(
        POSITION_JUMP_WARNING_M,
        linestyle="--",
        alpha=0.6,
        label="jump warning",
    )

    ax.set_title(
        "Estimated Position Change Between Updates"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Estimate jump [m]"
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
        "diagnostic_estimate_jump",
    )


# =============================================================================
# Main
# =============================================================================

def main():

    configure_style()

    DIAGNOSTICS_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    print()
    print("=" * 90)

    print(
        "DOPPLER LOCALIZATION FAILURE DIAGNOSTICS"
    )

    print("=" * 90)

    print(
        f"Estimator window : {WINDOW_S:.2f} s"
    )

    print(
        f"Doppler sigma    : "
        f"{DOPPLER_NOISE_STD_HZ:.2f} Hz"
    )

    print()

    all_results = {}

    for case_name in CASES:

        print()
        print(
            f"Processing "
            f"{LABELS[case_name]}..."
        )

        data = load_case(
            case_name
        )

        diagnostics = (
            compute_diagnostics(
                data
            )
        )

        all_results[
            case_name
        ] = diagnostics

        path = (
            save_diagnostics_csv(
                case_name,
                diagnostics,
            )
        )

        plot_case_diagnostics(
            case_name,
            data,
            diagnostics,
        )

        print_worst_events(
            case_name,
            diagnostics,
        )

        classify_failures(
            case_name,
            diagnostics,
        )

        print(
            f"Saved diagnostics: {path}"
        )

    plot_cross_case(
        all_results
    )

    print()
    print("=" * 90)

    print(
        "DIAGNOSTIC ANALYSIS COMPLETE"
    )

    print("=" * 90)

    print()
    print(
        "Figures and CSV files saved under:"
    )

    print(
        DIAGNOSTICS_ROOT
    )

    print()

    print(
        "Interpretation guide:"
    )

    print(
        "  1. Error spike + low sigma_min/lambda_min"
    )

    print(
        "       -> local observability / conditioning failure"
    )

    print(
        "  2. Error spike + small Doppler residual"
    )

    print(
        "       -> NLS may have converged to a wrong "
        "Doppler-compatible branch"
    )

    print(
        "  3. Error spike + large CV mismatch"
    )

    print(
        "       -> constant-velocity estimator model is "
        "inadequate for the maneuver"
    )

    print(
        "  4. Large estimate jump"
    )

    print(
        "       -> nonlinear solution likely switched branches"
    )

    print(
        "  5. Several symptoms simultaneously"
    )

    print(
        "       -> combined observability/model/nonconvexity failure"
    )


if __name__ == "__main__":
    main()