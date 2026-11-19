from __future__ import annotations

import csv
from pathlib import Path

import numpy as np

from rid_localization.config.loader import load_config
from rid_localization.experiments.aoa_attitude import (
    run_attitude_condition,
)


PROJECT_ROOT = Path(__file__).resolve().parents[1]

CONFIG_PATH = (
    PROJECT_ROOT
    / "configs"
    / "aoa_attitude_experiment.yaml"
)

OUTPUT_PATH = (
    PROJECT_ROOT
    / "results"
    / "aoa"
    / "attitude"
    / "data"
    / "attitude_summary.csv"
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
    print("AoA ATTITUDE-UNCERTAINTY EXPERIMENT")
    print("=" * 100)

    for index, attitude_noise in enumerate(
        experiment[
            "attitude_noise_std_deg"
        ]
    ):

        result = run_attitude_condition(
            base_config=base_config,
            attitude_noise_std_deg=float(
                attitude_noise
            ),
            phase_noise_std_deg=(
                phase_noise
            ),
            n_trials=n_trials,
            base_seed=(
                base_seed
                + index * 100_000
            ),
        )

        results.append(result)

        print(
            f"sigma_att = "
            f"{attitude_noise:5.2f} deg"
            f" | RMSE = "
            f"{np.nanmean(result.rmse_3d_m):8.3f} m"
            f" | H = "
            f"{np.nanmean(result.rmse_horizontal_m):8.3f} m"
            f" | V = "
            f"{np.nanmean(result.rmse_vertical_m):8.3f} m"
            f" | P95 = "
            f"{np.nanmean(result.p95_error_m):8.3f} m"
            f" | availability = "
            f"{100*np.nanmean(result.availability):6.2f}%"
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
            "attitude_noise_std_deg",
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
                result.attitude_noise_std_deg,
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