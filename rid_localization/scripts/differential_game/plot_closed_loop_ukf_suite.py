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
    / "closed_loop_ukf_suite"
)

RUNS = (
    ROOT
    / "runs"
)

FIGURES = (
    ROOT
    / "figures"
)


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
        "Optimal Observer / Random",

    "optimal_spoofer":
        "Random / Evasive",

    "zero_sum":
        "Zero-Sum",
}


def load(case):

    return np.load(
        RUNS
        / case
        / "trajectory.npz",
        allow_pickle=False,
    )


def save(fig, name):

    FIGURES.mkdir(
        parents=True,
        exist_ok=True,
    )

    fig.savefig(
        FIGURES
        / f"{name}.png",
        dpi=300,
        bbox_inches="tight",
    )

    fig.savefig(
        FIGURES
        / f"{name}.pdf",
        bbox_inches="tight",
    )

    plt.close(fig)


def main():

    data = {
        case:
            load(case)
        for case in CASES
    }

    # ================================================================
    # 3-D position error
    # ================================================================

    fig, ax = plt.subplots(
        figsize=(
            8,
            5,
        )
    )

    for case in CASES:

        ax.plot(
            data[case]["time"],
            data[case][
                "position_error_m"
            ],
            label=LABELS[case],
        )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "3-D position error [m]"
    )

    ax.set_title(
        "UKF Localization Error"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    ax.legend()

    fig.tight_layout()

    save(
        fig,
        "four_case_position_error",
    )

    # ================================================================
    # Horizontal error
    # ================================================================

    fig, ax = plt.subplots(
        figsize=(
            8,
            5,
        )
    )

    for case in CASES:

        ax.plot(
            data[case]["time"],
            data[case][
                "horizontal_error_m"
            ],
            label=LABELS[case],
        )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        "Horizontal error [m]"
    )

    ax.set_title(
        "UKF Horizontal Localization Error"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    ax.legend()

    fig.tight_layout()

    save(
        fig,
        "four_case_horizontal_error",
    )

    # ================================================================
    # Accumulated measurement FIM
    # ================================================================

    fig, ax = plt.subplots(
        figsize=(
            8,
            5,
        )
    )

    for case in CASES:

        ax.plot(
            data[case]["time"],
            data[case][
                "fim_logdet_accumulated"
            ],
            label=LABELS[case],
        )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        r"$\log\det(J+\epsilon I)$"
    )

    ax.set_title(
        "Accumulated Doppler Information"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    ax.legend()

    fig.tight_layout()

    save(
        fig,
        "four_case_accumulated_information",
    )

    # ================================================================
    # Posterior information
    # ================================================================

    fig, ax = plt.subplots(
        figsize=(
            8,
            5,
        )
    )

    for case in CASES:

        ax.plot(
            data[case]["time"],
            data[case][
                "posterior_information"
            ],
            label=LABELS[case],
        )

    ax.set_xlabel(
        "Time [s]"
    )

    ax.set_ylabel(
        r"$-\log\det(P_k)$"
    )

    ax.set_title(
        "UKF Posterior Information"
    )

    ax.grid(
        True,
        alpha=0.3,
    )

    ax.legend()

    fig.tight_layout()

    save(
        fig,
        "four_case_posterior_information",
    )

    # ================================================================
    # Error versus uncertainty
    # ================================================================

    for case in CASES:

        fig, ax = plt.subplots(
            figsize=(
                8,
                5,
            )
        )

        ax.plot(
            data[case]["time"],
            data[case][
                "position_error_m"
            ],
            label="Actual error",
        )

        ax.plot(
            data[case]["time"],
            data[case][
                "position_uncertainty_m"
            ],
            linestyle="--",
            label="UKF uncertainty",
        )

        ax.set_xlabel(
            "Time [s]"
        )

        ax.set_ylabel(
            "Position [m]"
        )

        ax.set_title(
            LABELS[case]
            +
            " — Error vs UKF Uncertainty"
        )

        ax.grid(
            True,
            alpha=0.3,
        )

        ax.legend()

        fig.tight_layout()

        save(
            fig,
            f"{case}_error_vs_uncertainty",
        )

    print(
        f"Figures saved under:\n"
        f"{FIGURES}"
    )


if __name__ == "__main__":
    main()