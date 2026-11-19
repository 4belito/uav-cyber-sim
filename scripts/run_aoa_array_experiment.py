from __future__ import annotations

import csv
from pathlib import Path

import numpy as np

from rid_localization.config.loader import load_config
from rid_localization.experiments.aoa_array import (
    run_array_condition,
)


PROJECT_ROOT = Path(__file__).resolve().parents[1]

CONFIG_PATH = (
    PROJECT_ROOT
    / "configs"
    / "aoa_array_experiment.yaml"
)

OUTPUT_PATH = (
    PROJECT_ROOT
    / "results"
    / "aoa"
    / "array"
    / "data"
    / "array_summary.csv"
)


def main():

    experiment = load_config(
        CONFIG_PATH
    )["experiment"]

    base_config = load_config(
        PROJECT_ROOT
        / experiment["base_config"]
    )

    phase_noise = float(
        experiment["phase_noise_std_deg"]
    )

    n_trials = int(
        experiment["monte_carlo_trials"]
    )

    base_seed = int(
        experiment["base_seed"]
    )

    results = []

    print()
    print("=" * 100)
    print("AoA ARRAY CONFIGURATION EXPERIMENT")
    print("=" * 100)

    for index, array_shape in enumerate(
        experiment["arrays"]
    ):

        rows, columns = (
            int(array_shape[0]),
            int(array_shape[1]),
        )

        result = run_array_condition(
            base_config=base_config,
            rows=rows,
            columns=columns,
            phase_noise_std_deg=phase_noise,
            n_trials=n_trials,
            base_seed=(
                base_seed
                + index * 100_000
            ),
        )

        results.append(result)

        print(
            f"{rows}x{columns}"
            f" | elements = "
            f"{result.num_elements:2d}"
            f" | aperture = "
            f"{100*result.aperture_x_m:6.2f} cm"
            f" | RMSE = "
            f"{np.nanmean(result.rmse_3d_m):8.3f} m"
            f" | H = "
            f"{np.nanmean(result.rmse_horizontal_m):8.3f} m"
            f" | V = "
            f"{np.nanmean(result.rmse_vertical_m):8.3f} m"
            f" | P95 = "
            f"{np.nanmean(result.p95_error_m):8.3f} m"
        )

    OUTPUT_PATH.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    with OUTPUT_PATH.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.writer(file)

        writer.writerow([
            "method",
            "rows",
            "columns",
            "num_elements",
            "aperture_x_m",
            "aperture_y_m",
            "phase_noise_std_deg",
            "trials",
            "rmse_3d_mean_m",
            "rmse_horizontal_mean_m",
            "rmse_vertical_mean_m",
            "p95_error_mean_m",
            "availability_mean",
        ])

        for result in results:

            writer.writerow([
                "AoA",
                result.rows,
                result.columns,
                result.num_elements,
                result.aperture_x_m,
                result.aperture_y_m,
                phase_noise,
                n_trials,
                np.nanmean(
                    result.rmse_3d_m
                ),
                np.nanmean(
                    result.rmse_horizontal_m
                ),
                np.nanmean(
                    result.rmse_vertical_m
                ),
                np.nanmean(
                    result.p95_error_m
                ),
                np.nanmean(
                    result.availability
                ),
            ])

    print()
    print(
        f"Saved data: {OUTPUT_PATH}"
    )


if __name__ == "__main__":
    main()