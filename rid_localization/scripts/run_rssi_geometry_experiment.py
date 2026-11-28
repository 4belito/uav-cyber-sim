from __future__ import annotations

import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from rid_localization.config.loader import load_config
from rid_localization.experiments.rssi_geometry import (
    run_geometry_condition,
)
from rid_localization.visualization.experiment_plots import (
    plot_geometry_components,
    plot_geometry_configuration,
    plot_geometry_rmse,
)
from rid_localization.visualization.export import (
    save_figure,
)
from copy import deepcopy

from rid_localization.config.factory import (
    build_simulation,
)

from rid_localization.experiments.rssi_geometry import (
    run_geometry_condition,
    set_geometry,
)


PROJECT_ROOT = (
    Path(__file__).resolve().parents[1]
)

EXPERIMENT_CONFIG = (
    PROJECT_ROOT
    / "configs"
    / "rssi_geometry_experiment.yaml"
)

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
    / "rssi"
    / "geometry"
)

DATA_DIR = RESULTS_ROOT / "data"
FIGURE_DIR = RESULTS_ROOT / "figures"


def main():

    experiment = load_config(
        EXPERIMENT_CONFIG
    )["experiment"]

    base_config = load_config(
        PROJECT_ROOT
        / experiment["base_config"]
    )

    noise_std_db = float(
        experiment["noise_std_db"]
    )

    n_trials = int(
        experiment["monte_carlo_trials"]
    )

    base_seed = int(
        experiment["base_seed"]
    )

    results = []

    print()
    print("=" * 90)
    print("RSSI GEOMETRY SENSITIVITY EXPERIMENT")
    print("=" * 90)

    print(
        f"RSSI sigma       : {noise_std_db:.2f} dB"
    )

    print(
        f"Trials/geometry  : {n_trials}"
    )

    print()

    for index, geometry in enumerate(
        experiment["geometries"]
    ):

        result = run_geometry_condition(
            base_config=base_config,
            geometry_name=geometry,
            noise_std_db=noise_std_db,
            n_trials=n_trials,
            base_seed=(
                base_seed
                + index * 100_000
            ),
        )

        results.append(result)

        print(
            f"{geometry:18s}"
            f" | RMSE = "
            f"{np.mean(result.rmse_3d_m):10.3f} m"
            f" | H = "
            f"{np.mean(result.rmse_horizontal_m):10.3f} m"
            f" | V = "
            f"{np.mean(result.rmse_vertical_m):10.3f} m"
            f" | P95 = "
            f"{np.mean(result.p95_error_m):10.3f} m"
            f" | kappa_med = "
            f"{np.mean(result.median_condition_number):10.3f}"
        )

    # ==========================================================
    # Save data
    # ==========================================================

    DATA_DIR.mkdir(
        parents=True,
        exist_ok=True,
    )

    csv_path = (
        DATA_DIR
        / "geometry_summary.csv"
    )

    with csv_path.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.writer(file)

        writer.writerow([
            "method",
            "geometry",
            "noise_std_db",
            "trials",
            "rmse_3d_mean_m",
            "rmse_3d_std_m",
            "rmse_horizontal_mean_m",
            "rmse_vertical_mean_m",
            "median_error_mean_m",
            "p95_error_mean_m",
            "max_error_mean_m",
            "availability_mean",
            "condition_number_median_mean",
            "condition_number_max_mean",
        ])

        for result in results:

            writer.writerow([
                "RSSI",
                result.name,
                noise_std_db,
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

                np.mean(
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

                np.mean(
                    result.median_condition_number
                ),

                np.mean(
                    result.max_condition_number
                ),
            ])

    print()
    print(
        f"Saved data: {csv_path}"
    )

    # ==========================================================
    # Figures
    # ==========================================================

    fig = plot_geometry_rmse(
        results
    )

    save_figure(
        fig,
        FIGURE_DIR,
        "geometry_vs_3d_rmse",
    )

    fig = plot_geometry_components(
        results
    )

    save_figure(
        fig,
        FIGURE_DIR,
        "geometry_horizontal_vertical_rmse",
    )

    # ==========================================================
    # Geometry configuration figures
    # ==========================================================

    geometry_figure_dir = (
        FIGURE_DIR
        / "configurations"
    )

    geometry_figure_dir.mkdir(
        parents=True,
        exist_ok=True,
    )

    for geometry_name in experiment[
        "geometries"
    ]:

        # Make an independent copy so that changing one
        # geometry does not affect another.
        geometry_config = deepcopy(
            base_config
        )

        # Configure observer geometry.
        set_geometry(
            geometry_config,
            geometry_name,
        )

        # For the configuration figure we do not care about
        # RSSI randomness. The figure is showing geometry only.
        geometry_config[
            "sensors"
        ][
            "rssi"
        ][
            "measurement_std_db"
        ] = 0.0

        simulation = build_simulation(
            geometry_config
        )

        simulation_result = (
            simulation.run()
        )

        fig_geometry = (
            plot_geometry_configuration(
                simulation_result=(
                    simulation_result
                ),
                geometry_name=(
                    geometry_name
                ),
            )
        )

        save_figure(
            fig=fig_geometry,
            output_dir=(
                geometry_figure_dir
            ),
            filename=(
                f"geometry_"
                f"{geometry_name}"
            ),
            dpi=250,
        )

    plt.show()


if __name__ == "__main__":
    main()