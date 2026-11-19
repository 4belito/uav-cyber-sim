from __future__ import annotations

import csv
from pathlib import Path

import numpy as np

from rid_localization.config.loader import (
    load_config,
)

from rid_localization.experiments.rssi_observer_count import (
    run_observer_count_condition,
)


PROJECT_ROOT = (
    Path(__file__)
    .resolve()
    .parents[1]
)

CONFIG_PATH = (
    PROJECT_ROOT
    / "configs"
    / "rssi_observer_count_experiment.yaml"
)

RESULTS_ROOT = (
    PROJECT_ROOT
    / "results"
    / "rssi"
    / "observer_count"
)

DATA_DIR = (
    RESULTS_ROOT
    / "data"
)


def main():

    experiment = load_config(
        CONFIG_PATH
    )["experiment"]

    base_config = load_config(
        PROJECT_ROOT
        / experiment[
            "base_config"
        ]
    )

    noise_std_db = float(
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

    results = []

    print()
    print("=" * 110)
    print(
        "RSSI OBSERVER COUNT — "
        "NESTED GEOMETRY EXPERIMENT"
    )
    print("=" * 110)

    print(
        f"RSSI sigma       : "
        f"{noise_std_db:.2f} dB"
    )

    print(
        f"Trials/condition : "
        f"{n_trials}"
    )

    print(
        "Geometry design  : "
        "nested subsets of one fixed "
        "8-UAV master formation"
    )

    print()

    # ==========================================================
    # Run experiment
    # ==========================================================

    for index, count in enumerate(
        experiment[
            "observer_counts"
        ]
    ):

        result = (
            run_observer_count_condition(
                base_config=base_config,

                num_observers=int(
                    count
                ),

                noise_std_db=(
                    noise_std_db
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

        print(
            f"N = {count:2d}"

            f" | RMSE = "
            f"{np.nanmean(result.rmse_3d_m):10.3f} m"

            f" | Median = "
            f"{np.nanmean(result.median_error_m):9.3f} m"

            f" | P95 = "
            f"{np.nanmean(result.p95_error_m):9.3f} m"

            f" | Max = "
            f"{np.nanmean(result.max_error_m):11.3f} m"

            f" | kappa_med = "
            f"{np.nanmean(result.median_condition_number):8.3f}"

            f" | kappa_P95 = "
            f"{np.nanmean(result.p95_condition_number):8.3f}"

            f" | avail = "
            f"{100*np.nanmean(result.availability):6.2f}%"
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
        / "observer_count_summary.csv"
    )

    with summary_path.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.writer(
            file
        )

        writer.writerow([
            "method",
            "num_observers",
            "noise_std_db",
            "trials",

            "rmse_3d_mean_m",
            "rmse_3d_std_m",

            "rmse_horizontal_mean_m",
            "rmse_vertical_mean_m",

            "mean_error_mean_m",
            "median_error_mean_m",
            "p95_error_mean_m",
            "max_error_mean_m",

            "availability_mean",

            "condition_number_median_mean",
            "condition_number_p95_mean",
            "condition_number_max_mean",
        ])

        for result in results:

            writer.writerow([
                "RSSI",

                result.num_observers,

                noise_std_db,

                n_trials,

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
                    result.mean_error_m
                ),

                np.nanmean(
                    result.median_error_m
                ),

                np.nanmean(
                    result.p95_error_m
                ),

                np.nanmean(
                    result.max_error_m
                ),

                np.nanmean(
                    result.availability
                ),

                np.nanmean(
                    result.median_condition_number
                ),

                np.nanmean(
                    result.p95_condition_number
                ),

                np.nanmean(
                    result.max_condition_number
                ),
            ])

    print()
    print(
        f"Saved summary: "
        f"{summary_path}"
    )

    # ==========================================================
    # Save trial-level CSV
    # ==========================================================

    trial_path = (
        DATA_DIR
        / "observer_count_trials.csv"
    )

    with trial_path.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:

        writer = csv.writer(
            file
        )

        writer.writerow([
            "num_observers",
            "trial",

            "rmse_3d_m",
            "rmse_horizontal_m",
            "rmse_vertical_m",

            "mean_error_m",
            "median_error_m",
            "p95_error_m",
            "max_error_m",

            "availability",

            "condition_number_median",
            "condition_number_p95",
            "condition_number_max",
        ])

        for result in results:

            for trial in range(
                len(
                    result.rmse_3d_m
                )
            ):

                writer.writerow([
                    result.num_observers,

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

                    result.mean_error_m[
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

                    result.median_condition_number[
                        trial
                    ],

                    result.p95_condition_number[
                        trial
                    ],

                    result.max_condition_number[
                        trial
                    ],
                ])

    print(
        f"Saved trials : "
        f"{trial_path}"
    )


if __name__ == "__main__":
    main()