from __future__ import annotations

import csv
import time
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from rid_localization.config.loader import load_config
from rid_localization.experiments.aoa_phase_noise import (
    run_phase_noise_condition,
)
from rid_localization.visualization.experiment_plots import (
    plot_aoa_phase_noise_bearing_error,
    plot_aoa_phase_noise_components,
    plot_aoa_phase_noise_position_rmse,
)
from rid_localization.visualization.export import (
    save_figure,
)


PROJECT_ROOT = (
    Path(__file__).resolve().parents[1]
)

CONFIG_PATH = (
    PROJECT_ROOT
    / "configs"
    / "aoa_phase_noise_experiment.yaml"
)

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
    / "aoa"
    / "noise"
)

DATA_DIR = RESULTS_ROOT / "data"
FIGURE_DIR = RESULTS_ROOT / "figures"


def main():

    experiment = load_config(
        CONFIG_PATH
    )["experiment"]

    base_config = load_config(
        PROJECT_ROOT
        / experiment["base_config"]
    )

    noise_levels = (
        experiment[
            "phase_noise_std_deg"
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

    results = []

    print()
    print("=" * 100)
    print(
        "AoA PHASE-NOISE SENSITIVITY EXPERIMENT"
    )
    print("=" * 100)

    print(
        f"Monte Carlo trials : "
        f"{n_trials}"
    )

    print(
        f"Conditions         : "
        f"{len(noise_levels)}"
    )

    print()

    experiment_start = (
        time.perf_counter()
    )

    for index, noise in enumerate(
        noise_levels
    ):

        start = time.perf_counter()

        result = (
            run_phase_noise_condition(
                base_config=base_config,
                phase_noise_std_deg=float(
                    noise
                ),
                n_trials=n_trials,
                base_seed=(
                    base_seed
                    + index * 100_000
                ),
            )
        )

        results.append(
            result
        )

        elapsed = (
            time.perf_counter()
            - start
        )

        print(
            f"sigma_phi = "
            f"{noise:5.1f} deg"

            f" | bearing mean = "
            f"{np.nanmean(result.mean_bearing_error_deg):7.3f} deg"

            f" | bearing P95 = "
            f"{np.nanmean(result.p95_bearing_error_deg):7.3f} deg"

            f" | 3D RMSE = "
            f"{np.nanmean(result.rmse_3d_m):9.3f} m"

            f" | H = "
            f"{np.nanmean(result.rmse_horizontal_m):9.3f} m"

            f" | V = "
            f"{np.nanmean(result.rmse_vertical_m):9.3f} m"

            f" | availability = "
            f"{100 * np.nanmean(result.availability):6.2f}%"

            f" | {elapsed:6.2f} s"
        )

    print()

    print(
        f"Total experiment time: "
        f"{time.perf_counter() - experiment_start:.2f} s"
    )

    # ==========================================================
    # Save summary CSV
    # ==========================================================

    DATA_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    summary_path = (
        DATA_DIR
        / "aoa_phase_noise_summary.csv"
    )

    with summary_path.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.writer(file)

        writer.writerow([
            "method",
            "phase_noise_std_deg",
            "trials",
            "bearing_error_mean_deg",
            "bearing_error_p95_mean_deg",
            "rmse_3d_mean_m",
            "rmse_3d_std_m",
            "rmse_horizontal_mean_m",
            "rmse_vertical_mean_m",
            "median_position_error_mean_m",
            "p95_position_error_mean_m",
            "availability_mean",
        ])

        for result in results:

            writer.writerow([
                "AoA",
                result.phase_noise_std_deg,
                n_trials,

                np.nanmean(
                    result.mean_bearing_error_deg
                ),

                np.nanmean(
                    result.p95_bearing_error_deg
                ),

                np.nanmean(
                    result.rmse_3d_m
                ),

                np.nanstd(
                    result.rmse_3d_m
                ),

                np.nanmean(
                    result.rmse_horizontal_m
                ),

                np.nanmean(
                    result.rmse_vertical_m
                ),

                np.nanmean(
                    result.median_position_error_m
                ),

                np.nanmean(
                    result.p95_position_error_m
                ),

                np.nanmean(
                    result.availability
                ),
            ])

    print(
        f"Saved data: {summary_path}"
    )

    # ==========================================================
    # Figures
    # ==========================================================

    fig = (
        plot_aoa_phase_noise_position_rmse(
            results
        )
    )

    save_figure(
        fig,
        FIGURE_DIR,
        "phase_noise_vs_3d_rmse",
    )

    fig = (
        plot_aoa_phase_noise_bearing_error(
            results
        )
    )

    save_figure(
        fig,
        FIGURE_DIR,
        "phase_noise_vs_bearing_error",
    )

    fig = (
        plot_aoa_phase_noise_components(
            results
        )
    )

    save_figure(
        fig,
        FIGURE_DIR,
        "phase_noise_horizontal_vertical_rmse",
    )

    plt.show()


if __name__ == "__main__":
    main()