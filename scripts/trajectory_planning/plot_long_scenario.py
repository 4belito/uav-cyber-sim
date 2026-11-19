from __future__ import annotations

from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


PROJECT_ROOT = Path(__file__).resolve().parents[2]

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
    / "doppler"
    / "trajectory_planning"
)

RUNS_ROOT = RESULTS_ROOT / "runs"
FIGURE_ROOT = RESULTS_ROOT / "figures"

STRATEGIES = [
    "constant_velocity",
    "circular",
    "geometry",
    "fim_mpc",
]

LABELS = {
    "constant_velocity": "Constant velocity",
    "circular": "Circular surveillance",
    "geometry": "Geometry heuristic",
    "fim_mpc": "FIM-MPC",
}


def configure_style():

    plt.rcParams.update({
        # Good size for 2x2 placement on a 16:9 slide.
        "figure.figsize": (6.2, 4.2),

        "font.size": 12,
        "axes.titlesize": 14,
        "axes.labelsize": 12,

        "xtick.labelsize": 10,
        "ytick.labelsize": 10,

        "legend.fontsize": 9,

        "lines.linewidth": 2.0,
        "lines.markersize": 5,

        "axes.grid": True,
        "grid.alpha": 0.25,
    })


def save_figure(
    fig,
    name: str,
):

    FIGURE_ROOT.mkdir(
        parents=True,
        exist_ok=True,
    )

    fig.savefig(
        FIGURE_ROOT / f"{name}.png",
        dpi=300,
        bbox_inches="tight",
    )

    fig.savefig(
        FIGURE_ROOT / f"{name}.pdf",
        bbox_inches="tight",
    )

    plt.close(fig)


def load_results():

    results = {}

    for strategy in STRATEGIES:

        path = (
            RUNS_ROOT
            / strategy
            / "trajectory.npz"
        )

        if not path.exists():
            raise FileNotFoundError(
                f"Missing result: {path}\n"
                "Run run_long_scenario.py first."
            )

        results[strategy] = np.load(
            path
        )

    return results


# ==============================================================
# Figure 1
# Information accumulation
# ==============================================================

def plot_logdet(
    results,
):

    fig, ax = plt.subplots()

    for strategy in STRATEGIES:

        data = results[strategy]

        ax.plot(
            data["time"],
            data["logdet"],
            label=LABELS[strategy],
        )

    ax.set_title(
        "Doppler Information Accumulation"
    )

    ax.set_xlabel(
        "Mission time [s]"
    )

    ax.set_ylabel(
        r"$\log\det(\mathbf{J})$"
    )

    ax.legend(
        frameon=False,
    )

    fig.tight_layout()

    save_figure(
        fig,
        "strategy_logdet_vs_time",
    )


# ==============================================================
# Figure 2
# Weakest information direction
# ==============================================================

def plot_lambda_min(
    results,
):

    fig, ax = plt.subplots()

    for strategy in STRATEGIES:

        data = results[strategy]

        values = np.maximum(
            data["lambda_min"],
            1e-12,
        )

        ax.semilogy(
            data["time"],
            values,
            label=LABELS[strategy],
        )

    ax.set_title(
        "Weakest Observed State Direction"
    )

    ax.set_xlabel(
        "Mission time [s]"
    )

    ax.set_ylabel(
        r"$\lambda_{\min}(\mathbf{J})$"
    )

    ax.legend(
        frameon=False,
    )

    fig.tight_layout()

    save_figure(
        fig,
        "strategy_lambda_min_vs_time",
    )


# ==============================================================
# Figure 3
# 3-D trajectory comparison
# ==============================================================

def plot_3d_trajectories(
    results,
):

    # This figure is intended as a larger standalone slide figure.
    fig = plt.figure(
        figsize=(8.0, 5.5)
    )

    ax = fig.add_subplot(
        111,
        projection="3d",
    )

    # Target is common to all strategies.
    target = (
        results["fim_mpc"][
            "target_positions"
        ]
    )

    ax.plot(
        target[:, 0],
        target[:, 1],
        target[:, 2],
        linewidth=3.0,
        label="Target",
    )

    # Show observer trajectories for all strategies.
    for strategy in STRATEGIES:

        positions = (
            results[strategy][
                "observer_positions"
            ]
        )

        for i in range(
            positions.shape[1]
        ):

            label = (
                LABELS[strategy]
                if i == 0
                else None
            )

            ax.plot(
                positions[:, i, 0],
                positions[:, i, 1],
                positions[:, i, 2],
                linewidth=1.5,
                alpha=0.8,
                label=label,
            )

    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")

    ax.set_title(
        "Observer Trajectories Over the 60-s Mission"
    )

    ax.view_init(
        elev=25,
        azim=-55,
    )

    ax.legend(
        frameon=False,
        fontsize=9,
    )

    fig.tight_layout()

    save_figure(
        fig,
        "all_strategy_3d_trajectories",
    )


# ==============================================================
# Figure 4
# Control effort through time
# ==============================================================

def plot_control_effort(
    results,
):

    fig, ax = plt.subplots()

    for strategy in STRATEGIES:

        data = results[strategy]

        accelerations = (
            data[
                "observer_accelerations"
            ]
        )

        # Sum squared acceleration over all UAVs.
        instantaneous_effort = np.sum(
            accelerations**2,
            axis=(1, 2),
        )

        ax.plot(
            data["time"],
            instantaneous_effort,
            label=LABELS[strategy],
        )

    ax.set_title(
        "Observer Maneuvering Effort"
    )

    ax.set_xlabel(
        "Mission time [s]"
    )

    ax.set_ylabel(
        r"$\sum_i \|\mathbf{a}_i\|^2$"
    )

    ax.legend(
        frameon=False,
    )

    fig.tight_layout()

    save_figure(
        fig,
        "strategy_control_effort_vs_time",
    )


# ==============================================================
# Figure 5
# Final information comparison
# ==============================================================

def plot_final_information(
    results,
):

    labels = [
        LABELS[s]
        for s in STRATEGIES
    ]

    values = [
        float(
            results[s]["logdet"][-1]
        )
        for s in STRATEGIES
    ]

    x = np.arange(
        len(
            STRATEGIES
        )
    )

    fig, ax = plt.subplots()

    bars = ax.bar(
        x,
        values,
    )

    ax.set_xticks(
        x
    )

    ax.set_xticklabels(
        labels,
        rotation=15,
        ha="right",
    )

    ax.set_ylabel(
        r"Final $\log\det(\mathbf{J})$"
    )

    ax.set_title(
        "Final Doppler Information"
    )

    ax.grid(
        True,
        axis="y",
        alpha=0.25,
    )

    for bar, value in zip(
        bars,
        values,
    ):

        ax.text(
            bar.get_x()
            + bar.get_width() / 2,
            value,
            f"{value:.1f}",
            ha="center",
            va="bottom",
            fontsize=9,
        )

    fig.tight_layout()

    save_figure(
        fig,
        "final_information_comparison",
    )


# ==============================================================
# Figure 6
# Information vs maneuver effort
# ==============================================================

def plot_information_vs_effort(
    results,
):

    information = []
    effort = []

    fig, ax = plt.subplots()

    for strategy in STRATEGIES:

        data = results[strategy]

        accelerations = (
            data[
                "observer_accelerations"
            ]
        )

        dt = float(
            np.mean(
                np.diff(
                    data["time"]
                )
            )
        )

        total_effort = float(
            np.sum(
                accelerations[:-1] ** 2
            )
            * dt
        )

        final_information = float(
            data["logdet"][-1]
        )

        effort.append(
            total_effort
        )

        information.append(
            final_information
        )

        ax.scatter(
            total_effort,
            final_information,
            s=70,
        )

        ax.annotate(
            LABELS[strategy],
            (
                total_effort,
                final_information,
            ),
            xytext=(6, 6),
            textcoords="offset points",
            fontsize=9,
        )

    ax.set_title(
        "Information vs Maneuvering Effort"
    )

    ax.set_xlabel(
        r"$\int \sum_i \|\mathbf{a}_i\|^2 dt$"
    )

    ax.set_ylabel(
        r"Final $\log\det(\mathbf{J})$"
    )

    fig.tight_layout()

    save_figure(
        fig,
        "information_vs_control_effort",
    )


def main():

    configure_style()

    results = load_results()

    plot_logdet(
        results
    )

    plot_lambda_min(
        results
    )

    plot_3d_trajectories(
        results
    )

    plot_control_effort(
        results
    )

    plot_final_information(
        results
    )

    plot_information_vs_effort(
        results
    )

    print()
    print(
        "Presentation figures generated:"
    )

    print(
        FIGURE_ROOT
    )


if __name__ == "__main__":
    main()