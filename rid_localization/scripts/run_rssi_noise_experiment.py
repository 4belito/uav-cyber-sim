from __future__ import annotations

import csv
import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from rid_localization.config.loader import (
    load_config,
)
from rid_localization.experiments.rssi_noise import (
    run_noise_condition,
)
from rid_localization.visualization.experiment_plots import (
    plot_rssi_noise_components,
    plot_rssi_noise_rmse,
)
from rid_localization.visualization.export import (
    save_figure,
)


# ==============================================================
# Paths
# ==============================================================

PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[1]
)

EXPERIMENT_CONFIG = (
    PROJECT_ROOT
    / "configs"
    / "rssi_noise_experiment.yaml"
)

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
    / "rssi"
    / "noise"
)

DATA_DIR = (
    RESULTS_ROOT
    / "data"
)

FIGURE_DIR = (
    RESULTS_ROOT
    / "figures"
)


def save_summary_csv(
    results,
    n_trials: int,
) -> Path:
    """
    Save aggregated Monte Carlo results.

    One row represents one RSSI noise condition.
    """

    DATA_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    output_path = (
        DATA_DIR
        / "rssi_noise_summary.csv"
    )

    with output_path.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.writer(file)

        writer.writerow([
            "method",
            "noise_std_db",
            "trials",
            "rmse_3d_mean_m",
            "rmse_3d_std_m",
            "rmse_horizontal_mean_m",
            "rmse_horizontal_std_m",
            "rmse_vertical_mean_m",
            "rmse_vertical_std_m",
            "median_error_mean_m",
            "p95_error_mean_m",
            "max_error_mean_m",
            "availability_mean",
        ])

        for result in results:

            writer.writerow([
                "RSSI",

                result.noise_std_db,

                n_trials,

                np.mean(
                    result.rmse_3d_m
                ),

                np.std(
                    result.rmse_3d_m
                ),

                np.mean(
                    result.rmse_horizontal_m
                ),

                np.std(
                    result.rmse_horizontal_m
                ),

                np.mean(
                    result.rmse_vertical_m
                ),

                np.std(
                    result.rmse_vertical_m
                ),

                np.mean(
                    result.median_error_m
                ),

                np.mean(
                    result.p95_error_m
                ),

                np.mean(
                    result.max_error_m
                ),

                np.mean(
                    result.availability
                ),
            ])

    return output_path


def save_trial_data_csv(
    results,
) -> Path:
    """
    Save individual Monte Carlo trial results.

    This is useful later for statistical analysis,
    confidence intervals, boxplots, and comparisons.
    """

    DATA_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    output_path = (
        DATA_DIR
        / "rssi_noise_trials.csv"
    )

    with output_path.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.writer(file)

        writer.writerow([
            "method",
            "noise_std_db",
            "trial",
            "rmse_3d_m",
            "rmse_horizontal_m",
            "rmse_vertical_m",
            "median_error_m",
            "p95_error_m",
            "max_error_m",
            "availability",
        ])

        for result in results:

            n_trials = len(
                result.rmse_3d_m
            )

            for trial in range(
                n_trials
            ):

                writer.writerow([
                    "RSSI",

                    result.noise_std_db,

                    trial,

                    result.rmse_3d_m[
                        trial
                    ],

                    result.rmse_horizontal_m[
                        trial
                    ],

                    result.rmse_vertical_m[
                        trial
                    ],

                    result.median_error_m[
                        trial
                    ],

                    result.p95_error_m[
                        trial
                    ],

                    result.max_error_m[
                        trial
                    ],

                    result.availability[
                        trial
                    ],
                ])

    return output_path


def print_summary(
    results,
) -> None:
    """
    Print experiment summary table.
    """

    print()
    print("=" * 100)
    print("SUMMARY")
    print("=" * 100)

    print(
        f"{'sigma [dB]':>12}"
        f"{'3D RMSE [m]':>16}"
        f"{'H RMSE [m]':>16}"
        f"{'V RMSE [m]':>16}"
        f"{'Median [m]':>16}"
        f"{'P95 [m]':>16}"
    )

    print("-" * 92)

    for result in results:

        print(
            f"{result.noise_std_db:12.2f}"

            f"{np.mean(result.rmse_3d_m):16.3f}"

            f"{np.mean(result.rmse_horizontal_m):16.3f}"

            f"{np.mean(result.rmse_vertical_m):16.3f}"

            f"{np.mean(result.median_error_m):16.3f}"

            f"{np.mean(result.p95_error_m):16.3f}"
        )


def main():

    # ==========================================================
    # Load experiment configuration
    # ==========================================================

    experiment_config = (
        load_config(
            EXPERIMENT_CONFIG
        )
    )

    experiment = (
        experiment_config[
            "experiment"
        ]
    )

    base_config_path = (
        PROJECT_ROOT
        / experiment[
            "base_config"
        ]
    )

    base_config = load_config(
        base_config_path
    )

    noise_levels = (
        experiment[
            "noise_std_db"
        ]
    )

    n_trials = int(
        experiment[
            "monte_carlo_trials"
        ]
    )

    base_seed = int(
        experiment[
            "base_seed"
        ]
    )

    # ==========================================================
    # Experiment information
    # ==========================================================

    print()
    print("=" * 100)
    print(
        "RSSI NOISE SENSITIVITY EXPERIMENT"
    )
    print("=" * 100)

    print(
        f"Base scenario       : "
        f"{base_config_path.name}"
    )

    print(
        f"Monte Carlo trials  : "
        f"{n_trials}"
    )

    print(
        f"Noise conditions    : "
        f"{len(noise_levels)}"
    )

    print(
        f"Total simulations   : "
        f"{n_trials * len(noise_levels)}"
    )

    print()

    # ==========================================================
    # Run experiment
    # ==========================================================

    results = []

    start_time = (
        time.perf_counter()
    )

    for index, noise_std_db in enumerate(
        noise_levels
    ):

        condition_start = (
            time.perf_counter()
        )

        result = run_noise_condition(
            base_config=base_config,

            noise_std_db=(
                noise_std_db
            ),

            n_trials=n_trials,

            base_seed=(
                base_seed
                + index * 100_000
            ),
        )

        results.append(
            result
        )

        elapsed = (
            time.perf_counter()
            - condition_start
        )

        print(
            f"sigma = "
            f"{noise_std_db:4.1f} dB"

            f" | 3D RMSE = "
            f"{np.mean(result.rmse_3d_m):9.3f} m"

            f" | H = "
            f"{np.mean(result.rmse_horizontal_m):9.3f} m"

            f" | V = "
            f"{np.mean(result.rmse_vertical_m):9.3f} m"

            f" | P95 = "
            f"{np.mean(result.p95_error_m):9.3f} m"

            f" | availability = "
            f"{100.0 * np.mean(result.availability):6.2f}%"

            f" | {elapsed:6.2f} s"
        )

    total_elapsed = (
        time.perf_counter()
        - start_time
    )

    print()
    print("-" * 100)

    print(
        f"Total experiment time: "
        f"{total_elapsed:.2f} s"
    )

    # ==========================================================
    # Print summary
    # ==========================================================

    print_summary(
        results
    )

    # ==========================================================
    # Save numerical data
    # ==========================================================

    summary_path = (
        save_summary_csv(
            results=results,
            n_trials=n_trials,
        )
    )

    trials_path = (
        save_trial_data_csv(
            results=results,
        )
    )

    print()
    print("=" * 100)
    print("SAVED DATA")
    print("=" * 100)

    print(
        f"Summary data : "
        f"{summary_path}"
    )

    print(
        f"Trial data   : "
        f"{trials_path}"
    )

    # ==========================================================
    # Generate presentation figures
    # ==========================================================

    FIGURE_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    # ----------------------------------------------------------
    # Figure 1:
    # RSSI uncertainty vs 3-D localization RMSE
    # ----------------------------------------------------------

    fig_rmse = (
        plot_rssi_noise_rmse(
            results
        )
    )

    save_figure(
        fig=fig_rmse,
        output_dir=FIGURE_DIR,
        filename=(
            "rssi_noise_vs_3d_rmse"
        ),
        dpi=250,
    )

    # ----------------------------------------------------------
    # Figure 2:
    # Horizontal vs vertical error
    # ----------------------------------------------------------

    fig_components = (
        plot_rssi_noise_components(
            results
        )
    )

    save_figure(
        fig=fig_components,
        output_dir=FIGURE_DIR,
        filename=(
            "rssi_noise_horizontal_vertical_rmse"
        ),
        dpi=250,
    )

    # ==========================================================
    # Display figures
    # ==========================================================

    plt.show()


if __name__ == "__main__":
    main()