from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[2]
)

ROOT = (
    PROJECT_ROOT
    / "results"
    / "doppler"
    / "differential_game"
    / "closed_loop_zero_sum_ukf"
)

DATA_PATH = (
    ROOT
    / "closed_loop_run.npz"
)

FIGURE_ROOT = (
    ROOT
    / "figures"
)


def save(
    fig,
    name,
):

    FIGURE_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    fig.savefig(
        FIGURE_ROOT
        / f"{name}.png",
        dpi=300,
        bbox_inches="tight",
    )

    fig.savefig(
        FIGURE_ROOT
        / f"{name}.pdf",
        bbox_inches="tight",
    )

    plt.close(
        fig
    )


def main():

    data = np.load(
        DATA_PATH
    )

    time = (
        data[
            "time"
        ]
    )

    true_spoofer = (
        data[
            "true_spoofer_states"
        ]
    )

    estimated_spoofer = (
        data[
            "estimated_spoofer_states"
        ]
    )

    position_error = (
        data[
            "position_error_m"
        ]
    )

    horizontal_error = (
        data[
            "horizontal_error_m"
        ]
    )

    vertical_error = (
        data[
            "vertical_error_m"
        ]
    )

    uncertainty = (
        data[
            "position_uncertainty_m"
        ]
    )

    nis = (
        data[
            "nis"
        ]
    )

    # -----------------------------------------------------------------
    # Position error
    # -----------------------------------------------------------------

    fig, ax = plt.subplots()

    ax.plot(
        time,
        position_error,
        label="3-D",
    )

    ax.plot(
        time,
        horizontal_error,
        label="Horizontal",
    )

    ax.plot(
        time,
        vertical_error,
        label="Vertical",
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Error [m]"
    )

    ax.set_title(
        "Closed-Loop Zero-Sum UKF Localization"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    ax.legend()

    fig.tight_layout()

    save(
        fig,
        "localization_error",
    )

    # -----------------------------------------------------------------
    # Error versus covariance
    # -----------------------------------------------------------------

    fig, ax = plt.subplots()

    ax.plot(
        time,
        position_error,
        label="Actual position error",
    )

    ax.plot(
        time,
        uncertainty,
        linestyle="--",
        label="UKF position uncertainty",
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Position [m]"
    )

    ax.set_title(
        "UKF Error vs Predicted Uncertainty"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    ax.legend()

    fig.tight_layout()

    save(
        fig,
        "error_vs_uncertainty",
    )

    # -----------------------------------------------------------------
    # NIS
    # -----------------------------------------------------------------

    fig, ax = plt.subplots()

    ax.plot(
        time[:-1],
        nis,
    )

    ax.axhline(
        16.27,
        linestyle="--",
        label="NIS gate",
    )

    ax.set_yscale(
        "log"
    )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "NIS"
    )

    ax.set_title(
        "UKF Innovation Consistency"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    ax.legend()

    fig.tight_layout()

    save(
        fig,
        "nis",
    )

    # -----------------------------------------------------------------
    # 3-D true versus estimated trajectory
    # -----------------------------------------------------------------

    fig = plt.figure(
        figsize=(
            8,
            6,
        )
    )

    ax = fig.add_subplot(
        111,
        projection="3d",
    )

    ax.plot(
        true_spoofer[:, 0],
        true_spoofer[:, 1],
        true_spoofer[:, 2],
        label="True spoofer",
    )

    ax.plot(
        estimated_spoofer[:, 0],
        estimated_spoofer[:, 1],
        estimated_spoofer[:, 2],
        linestyle="--",
        label="UKF estimate",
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

    ax.set_title(
        "Closed-Loop Zero-Sum Tracking"
    )

    ax.legend()

    fig.tight_layout()

    save(
        fig,
        "true_vs_estimated_3d",
    )

    print(
        f"Figures saved under:\n{FIGURE_ROOT}"
    )


if __name__ == "__main__":
    main()